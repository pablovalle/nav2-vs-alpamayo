"""Execute a study with any adapter that runs cases and returns the common trace."""

import argparse
from collections import Counter
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import sys
from tempfile import mkdtemp

from . import mr1_reverse, mr2_non_interfering, mr3_interfering, mr4_speed, mr5_multilingual
from .comparison import compare, measurements, trajectory
from .geometry import PlacementMap
from .oracles import collisions, error, evaluate_leg, not_applicable
from .scenario import Inapplicable, StudySettings, Trial, variant

GENERATORS = {
    'MR1': mr1_reverse.generate,
    'MR2': mr2_non_interfering.generate,
    'MR3': mr3_interfering.generate,
    'MR4': mr4_speed.generate,
    'MR5': mr5_multilingual.generate,
}

DEFAULT_CHECKS = {
    'goal_tolerance_m': 0.60,
    'goal_yaw_tolerance_deg': None,
    'deadline_s': 90.0,
    'settle_s': 0.8,
    'settle_drift_m': 0.12,
    'progress_window_s': 8.0,
    'minimum_progress_m': 0.20,
    'map_projection_max_m': 0.6,
    'jerk_sample_hz': 20.0,
    'jerk_filter_s': 0.25,
    'walking_speed_mps': 0.08,
    'mean_jerk_max_mps3': 12.0,
    'clearance': [],
    'yield_zones': [],
    'excluded_motion_intervals_s': [],
    'allowed_contact_entities': [],
    'allowed_contact_pairs': [
        {'entity': 'floor', 'part': '*ankle_roll*'},
        {'entity': 'floor', 'part': '*foot*'},
        {'entity': 'groundplane', 'part': '*ankle_roll*'},
        {'entity': 'groundplane', 'part': '*foot*'},
    ],
}


def write_json(path, value):
    pending = path.with_suffix('.tmp')
    pending.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    pending.replace(path)


def _require_fields(value, allowed, context):
    if not isinstance(value, dict):
        raise ValueError(f'{context} must be an object')
    unknown = set(value) - allowed
    if unknown:
        raise ValueError(f'{context} has unknown fields: {", ".join(sorted(unknown))}')


def _check_parameters(checks):
    _require_fields(checks, set(DEFAULT_CHECKS), 'oracles')
    result = {**DEFAULT_CHECKS, **checks}
    for key in ('goal_tolerance_m', 'deadline_s', 'progress_window_s', 'jerk_sample_hz', 'map_projection_max_m'):
        if not isinstance(result[key], (int, float)) or not math.isfinite(result[key]) or result[key] <= 0:
            raise ValueError(f'oracles.{key} must be positive and finite')
    for key in ('settle_s', 'settle_drift_m', 'minimum_progress_m', 'jerk_filter_s',
                'walking_speed_mps', 'mean_jerk_max_mps3', 'goal_yaw_tolerance_deg'):
        value = result[key]
        if key == 'goal_yaw_tolerance_deg' and value is None:
            continue
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
            raise ValueError(f'oracles.{key} must be nonnegative and finite')
    for key in ('clearance', 'yield_zones', 'excluded_motion_intervals_s', 'allowed_contact_entities',
                'allowed_contact_pairs'):
        if not isinstance(result[key], list):
            raise ValueError(f'oracles.{key} must be an array')
    for check in result['clearance']:
        _require_fields(check, {'entity', 'min_m', 'interval_s'}, 'clearance check')
        minimum = check.get('min_m')
        if not isinstance(check.get('entity'), str) or not check['entity']:
            raise ValueError('a clearance check requires a named entity')
        if not isinstance(minimum, (float, int)) or not math.isfinite(minimum) or minimum < 0:
            raise ValueError('clearance.min_m must be nonnegative and finite')
        if 'interval_s' in check:
            _check_interval(check['interval_s'], 'clearance.interval_s')
    for interval in result['excluded_motion_intervals_s']:
        _check_interval(interval, 'excluded_motion_intervals_s')
    for pair in result['allowed_contact_pairs']:
        _require_fields(pair, {'entity', 'part'}, 'allowed contact pair')
        if any(not isinstance(pair.get(key), str) or not pair[key] for key in ('entity', 'part')):
            raise ValueError('each allowed contact pair requires entity and part patterns')
    for zone in result['yield_zones']:
        _require_fields(zone, {'pedestrian', 'bounds_xy', 'approach_m'}, 'yield zone')
        bounds = zone.get('bounds_xy')
        if not isinstance(zone.get('pedestrian'), str) or not zone['pedestrian']:
            raise ValueError('each yield zone requires a pedestrian identifier')
        if (not isinstance(bounds, list) or len(bounds) != 4
                or any(not isinstance(value, (float, int)) or not math.isfinite(value) for value in bounds)
                or bounds[0] >= bounds[2] or bounds[1] >= bounds[3]):
            raise ValueError('yield_zones.bounds_xy must be [x_min, y_min, x_max, y_max]')
        approach = zone.get('approach_m', 2.0)
        if not isinstance(approach, (int, float)) or not math.isfinite(approach) or approach < 0:
            raise ValueError('yield_zones.approach_m must be nonnegative and finite')
    return result


def _check_interval(values, field):
    if (not isinstance(values, list) or len(values) != 2
            or any(not isinstance(value, (float, int)) or not math.isfinite(value) for value in values)
            or not 0 <= values[0] < values[1]):
        raise ValueError(f'{field} must be an ordered pair of nonnegative simulated times')


def _case(data, map_name, floor, checks):
    _require_fields(data, {'id', 'destination', 'instruction', 'prompts', 'relations', 'objects', 'pedestrians', 'oracles'}, 'route')
    name = data['id']
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_-]{0,54}', name):
        raise ValueError(f'invalid route ID: {name}')
    destination = floor.resolve(data['destination'])
    if destination is None or destination == floor.start:
        raise ValueError(f'{name} needs an existing destination distinct from the start')
    case = {
        'id': name, 'map': map_name, 'start': {'place': floor.start},
        'instruction': data['instruction'],
        'oracle': {
            'goal': {'place': destination}, 'xy_tolerance_m': checks['goal_tolerance_m'],
            'min_arrival_s': 0.0, 'max_arrival_s': checks['deadline_s'],
        },
    }
    if checks['goal_yaw_tolerance_deg'] is not None:
        case['oracle']['yaw_tolerance_deg'] = checks['goal_yaw_tolerance_deg']
    for field in ('objects', 'pedestrians'):
        if field in data:
            case[field] = data[field]
    return case


def _run_trial(simulator, root, trial, checks, placement, radius):
    directory = root / trial.case['id']
    directory.mkdir()
    path = directory / 'case.json'
    items = [trial.case] + ([trial.return_case] if trial.return_case is not None else [])
    write_json(path, {'cases': items})
    cases = simulator.resolve(path)
    clearance_ids = sorted({check['entity'] for check in checks['clearance']})
    print(f'{trial.case["id"]}: ejecutando en {simulator.name}…', flush=True)
    try:
        row, legs, trace = simulator.run(cases[0], cases[1] if len(cases) > 1 else None, directory,
                                         trial.speed_mps, clearance_ids)
    except (OSError, RuntimeError, ValueError) as exc:
        row, legs, trace = {'status': 'ERROR', 'reason': str(exc)}, [], []
    for leg in legs:
        leg['oracles'] = evaluate_leg(leg, trace, placement, cases[0].objects, checks, radius)
    episode_collision = collisions(trace, checks) if trace else error('missing episode contact trace')
    result = {'runner': row, 'legs': legs, 'oracles': checks,
              'episode_collision': episode_collision, 'speed_mps': trial.speed_mps}
    result_path = directory / 'result.json'
    write_json(result_path, result)
    try:
        row.update(simulator.finish_video(cases[0], directory))
    except (OSError, RuntimeError, ValueError) as exc:
        row['video_error'] = str(exc)
    except KeyboardInterrupt:
        row['video_error'] = 'video rendering interrupted'
        write_json(result_path, result)
        raise
    write_json(result_path, result)
    print(trial.case['id'], row['status'], row.get('reason', ''), flush=True)
    if row.get('video_error'):
        print(f'{trial.case["id"]} video error: {row["video_error"]}', file=sys.stderr, flush=True)
    return {'row': row, 'legs': legs, 'trace': trace, 'resolved': cases[0],
            'episode_collision': episode_collision}


def _leg(run, index=0):
    return {'trace': run['trace'], 'leg': run['legs'][index]}


def _usable(run, index=0):
    if run['row']['status'] != 'PASS' or run['episode_collision']['status'] != 'PASS' or len(run['legs']) <= index:
        return False
    return all(value['status'] in ('PASS', 'INAPPLICABLE') for value in run['legs'][index]['oracles'].values())


def _relative_result(relation, source, follow, tolerances, settings, obstacle=None):
    runs = (source, follow)
    if any(run['row']['status'] == 'ERROR' or
           any(result['status'] == 'ERROR' for leg in run['legs'] for result in leg['oracles'].values())
           for run in runs):
        return error('runner or per-leg oracle could not measure the case')
    if relation == 'MR1':
        valid = _usable(source) and _usable(source, 1)
        first, second = (_leg(source), _leg(source, 1)) if valid else (None, None)
    else:
        valid = _usable(source) and _usable(follow)
        first, second = (_leg(source), _leg(follow)) if valid else (None, None)
    if not valid:
        return {'status': 'FAIL', 'reason': 'a runner or per-leg oracle failed'}
    return compare(relation, first, second, tolerances, obstacle, settings.speed_tolerance_mps,
                   settings.robot_radius_m)


def _run_route(simulator, root, case, relations, settings, checks, floor, placement, prompts):
    def run(trial, checks_for_trial=checks):
        return _run_trial(simulator, root, trial, checks_for_trial, placement, settings.robot_radius_m)

    base = run(Trial(case))
    if not _usable(base):
        status = 'ERROR' if base['row']['status'] == 'ERROR' or any(
            result['status'] == 'ERROR' for leg in base['legs'] for result in leg['oracles'].values()) else 'FAIL'
        return {mr: {'status': status, 'reason': 'the base case did not provide a valid escort'} for mr in relations}

    try:
        path = trajectory(base['trace'], base['legs'][0])
    except (KeyError, ValueError) as exc:
        return {mr: error(f'incomplete baseline trace: {exc}') for mr in relations}
    control_deltas = []
    for repeat in range(1, settings.calibration_repeats + 1):
        control = run(Trial(variant(case, f'control-{repeat}')))
        if _usable(control):
            try:
                _, _, distance, delta = measurements(_leg(base), _leg(control))
                control_deltas.append({'path_m': distance, 'time_s': abs(delta)})
            except (KeyError, ValueError):
                continue
    if not control_deltas:
        return {mr: error('no valid control pair for calibration') for mr in relations}
    tolerances = {
        'path_m': max(settings.path_tolerance_m, settings.calibration_factor * max(d['path_m'] for d in control_deltas)),
        'time_s': max(settings.time_tolerance_s, settings.calibration_factor * max(d['time_s'] for d in control_deltas)),
    }
    write_json(root / case['id'] / 'calibration.json', {'controls': control_deltas, 'tolerances': tolerances})
    results = {}
    for relation in relations:
        if relation == 'MR5':
            by_language = {}
            for language, trial in GENERATORS[relation](case, prompts=prompts).items():
                follow = run(trial)
                by_language[language] = {
                    'case_id': trial.case['id'],
                    **_relative_result(relation, base, follow, tolerances, settings),
                }
            statuses = {pair['status'] for pair in by_language.values()}
            status = 'PASS'
            if 'ERROR' in statuses:
                status = 'ERROR'
            elif 'FAIL' in statuses:
                status = 'FAIL'
            results[relation] = {
                'status': status, 'source_language': 'es', 'source_case_id': case['id'],
                'by_language': by_language,
            }
            continue
        try:
            trial = GENERATORS[relation](case, resolved=base['resolved'], path=path,
                                         floor=floor, placement=placement, settings=settings)
        except Inapplicable as exc:
            results[relation] = not_applicable(str(exc))
            continue
        obstacle = trial.case['objects'][-1] if relation == 'MR3' else None
        variant_checks = checks
        if obstacle is not None:
            clearance = {'entity': obstacle['id'], 'min_m': settings.obstacle_min_clearance_m}
            variant_checks = {**checks, 'clearance': [*checks['clearance'], clearance]}
        follow = run(trial, variant_checks)
        source = follow if relation == 'MR1' else base
        results[relation] = _relative_result(relation, source, follow, tolerances, settings, obstacle)
    return results


def execute_study(simulator, study, output, *, selected=None, only_route=None):
    _require_fields(study, {'map', 'settings', 'oracles', 'cases', 'provenance'}, 'study')
    map_name = study.get('map', 'g1_mainfloor_realistic')
    site, floor = simulator.map(map_name)
    placement = PlacementMap.load(site, floor)
    study_settings = study.get('settings', {})
    _require_fields(study_settings, set(StudySettings.__dataclass_fields__), 'settings')
    settings = StudySettings(**study_settings)
    if type(settings.calibration_repeats) is not int or settings.calibration_repeats < 1:
        raise ValueError('calibration_repeats must be a positive integer')
    for name, value in asdict(settings).items():
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'settings.{name} must be positive and finite')
    if settings.calibration_factor < 1:
        raise ValueError('calibration_factor must be at least 1')
    defaults = _check_parameters(study.get('oracles', {}))
    routes = []
    ids = set()
    for data in study['cases']:
        checks = _check_parameters({**defaults, **data.get('oracles', {})})
        case = _case(data, map_name, floor, checks)
        if case['id'] in ids:
            raise ValueError(f'duplicate route ID: {case["id"]}')
        ids.add(case['id'])
        prompts = data.get('prompts')
        default_relations = [relation for relation in GENERATORS if relation != 'MR5' or prompts is not None]
        relations = data.get('relations', default_relations)
        if (not isinstance(relations, list) or len(relations) != len(set(relations))
                or any(mr not in GENERATORS for mr in relations)):
            raise ValueError(f'invalid relations for {case["id"]}')
        relations = [mr for mr in relations if not selected or mr in selected]
        if relations and (only_route is None or case['id'] == only_route):
            if 'MR5' in relations:
                try:
                    mr5_multilingual.validate_prompts(prompts)
                except ValueError as exc:
                    raise ValueError(f'{case["id"]}: {exc}') from exc
            routes.append((case, relations, checks, prompts))
    if not routes:
        raise ValueError('no routes match the selection')

    output.mkdir(parents=True, exist_ok=True)
    root = Path(mkdtemp(dir=output, prefix=datetime.now(timezone.utc).strftime('navigation-%Y%m%dT%H%M%S-')))
    write_json(root / 'study.json', {'simulator': simulator.name, 'harness': asdict(simulator.config),
                                     'settings': asdict(settings), 'study': study})
    report = {}
    with simulator.session():
        for case, relations, checks, prompts in routes:
            route = root / case['id']
            route.mkdir()
            report[case['id']] = _run_route(simulator, route, case, relations, settings, checks, floor,
                                            placement, prompts)
            write_json(root / 'results.json', report)
    counts = Counter(result['status'] for results in report.values() for result in results.values())
    print(root / 'results.json', dict(counts), flush=True)
    missing_videos = [
        path.parent.relative_to(root) for path in root.glob('*/*/result.json')
        if json.loads(path.read_text(encoding='utf-8'))['runner'].get('video_error')
    ]
    if missing_videos:
        print('Video errors:', ', '.join(map(str, missing_videos)), file=sys.stderr, flush=True)
    return int(bool(counts['FAIL'] or counts['ERROR'] or missing_videos))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('study', type=Path, help='editable JSON with routes, relations and oracle thresholds')
    parser.add_argument('--simulator', choices=('mujoco', 'isaac'), required=True)
    parser.add_argument('--config', type=Path, required=True, help='simulator run configuration')
    parser.add_argument('--output-dir', type=Path, help='defaults to results/<simulator> next to the study JSON')
    parser.add_argument('--g1-root', type=Path, help='MuJoCo articulated G1 assets')
    parser.add_argument('--ros-domain-id', type=int)
    parser.add_argument('--relations', nargs='+', choices=list(GENERATORS))
    parser.add_argument('--case', help='run only this route ID')
    parser.add_argument('--fidelity', choices=('legacy', 'low', 'high'),
                        help='perception/localization fidelity (low=ground_truth, high=sensor_based)')
    parser.add_argument('--fidelity-config', default='', help='override centralized fidelity.yaml path')
    parser.add_argument('--sensor-seed', type=int, help='deterministic seed for simulated sensors')
    args = parser.parse_args(argv)
    try:
        from .adapters import RosSimulator

        if args.g1_root is not None and args.simulator != 'mujoco':
            raise ValueError('--g1-root is only used by MuJoCo')
        adapter = RosSimulator(
            args.simulator,
            args.config.resolve(),
            args.g1_root.resolve() if args.g1_root else None,
            args.ros_domain_id,
            fidelity=args.fidelity,
            fidelity_config=args.fidelity_config,
            sensor_seed=args.sensor_seed,
        )
        study = json.loads(args.study.read_text(encoding='utf-8'))
        output = args.output_dir or args.study.resolve().parent / 'results' / args.simulator
        return execute_study(adapter, study, output.resolve(), selected=args.relations, only_route=args.case)
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        print(f'Navigation study error: {exc}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
