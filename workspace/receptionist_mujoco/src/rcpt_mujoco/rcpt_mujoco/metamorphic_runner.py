"""Run source cases, generate follow-ups, and evaluate each source–follow-up pair."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
from dataclasses import asdict, dataclass, replace
from datetime import datetime, timezone
from functools import lru_cache
import json
import os
from pathlib import Path
import random
import subprocess
import sys
from tempfile import mkdtemp

from .avatars import docker_avatar_options
from .suite import Case, _read_json, load_config, resolve_suite
from .suite_runner import FIELDS as CASE_FIELDS

PAIR_FIELDS = (
    'source_suite', 'source_case_id', 'source_run_id', 'followup_case_id', 'relation', 'map',
    'source_case_status', 'followup_case_status', 'source_goal', 'followup_goal', 'followup_outcome',
    'forbidden_intent', 'dispatched_destinations',
    'source_arrival_s', 'followup_arrival_s', 'arrival_delta_s', 'path_distance_m',
    'path_tolerance_m', 'time_tolerance_s', 'control_pairs',
    'object_x_m', 'object_y_m', 'object_radius_m', 'source_object_clearance_m', 'followup_object_clearance_m',
    'source_trajectory', 'followup_trajectory', 'verdict', 'reason',
)


@dataclass
class SourceCase:
    suite: str
    original_id: str
    raw: dict
    case: Case


def _write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')


def _write_csv(path, fields, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _dock(args, config, output, assets):
    output.mkdir(parents=True, exist_ok=True)
    image = 'receptionist-mujoco:g1' if assets else 'receptionist-mujoco:humble'
    command = ['docker', 'run', '--rm', '--init', '--pull=never', '--shm-size=512m',
               '--user', f'{os.getuid()}:{os.getgid()}',
               '--env', 'HOME=/tmp', '--env', f'RCPT_RUN_DISPLAY_ROOT={output}', '--network',
               'none' if config.nlu_backend == 'rule' else 'bridge']
    if sys.platform == 'linux' and config.nlu_backend != 'rule':
        command.extend(['--add-host', 'host.docker.internal:host-gateway'])
    sources = [f'/inputs/source-{i}/{path.name}' for i, path in enumerate(args.sources)]
    mounts = [(args.config, '/inputs/config.json'), (args.study, '/inputs/study.json'), *zip(args.sources, sources)]
    for source, target in mounts:
        command.extend(['--mount', f'type=bind,source={source},target={target},readonly'])
    command.extend(['--mount', f'type=bind,source={output},target=/runs'])
    command.extend(docker_avatar_options(args.docker_workspace, config.avatar_root, config.video))
    if assets:
        if not assets.is_dir():
            raise ValueError(f'cannot find Unitree RL Gym assets at {assets}')
        command.extend(['--mount', f'type=bind,source={assets},target=/unitree_rl_gym,readonly'])
    command.extend([image, 'ros2', 'run', 'rcpt_mujoco', 'run_metamorphic', *sources,
                    '--config', '/inputs/config.json', '--study', '/inputs/study.json', '--output-dir', '/runs'])
    if assets:
        command.extend(['--g1-root', '/unitree_rl_gym'])
    os.execvp('docker', command)


def _run_phase(root, name, cases, config_file, assets, workers, *, retry_startup=True):
    from .case_runner import _stop_launch

    jobs, rows = [], {}
    count = min(workers, len(cases))
    print(f'{name}: {len(cases)} cases across {count} simulator workers', flush=True)
    if count:
        first_domain = random.randint(60, 101 - count)
        env = os.environ.copy()
        env.pop('RCPT_RUN_DISPLAY_ROOT', None)
        try:
            for worker in range(count):
                shard = cases[worker::count]
                directory = root / name / f'worker-{worker + 1}'
                directory.mkdir(parents=True)
                suite = directory / 'suite.json'
                _write_json(suite, {'cases': shard})
                command = [sys.executable, '-m', 'rcpt_mujoco.suite_runner', str(suite), '--config', str(config_file),
                           '--output-dir', str(directory / 'runs'), '--ros-domain-id', str(first_domain + worker)]
                if assets:
                    command.extend(['--g1-root', str(assets)])
                with (directory / 'worker.log').open('w', encoding='utf-8') as log:
                    process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                               start_new_session=True)
                jobs.append((process, directory, shard))
            for process, directory, shard in jobs:
                code = process.wait()
                for results in (directory / 'runs').glob('*/results.csv'):
                    with results.open(encoding='utf-8', newline='') as stream:
                        for row in csv.DictReader(stream):
                            for key in ('log_path', 'trajectory_path', 'video_path', 'simulation_report_path'):
                                if row.get(key):
                                    row[key] = str((results.parent / row[key]).relative_to(root))
                            rows[row['case_id']] = row
                for item in shard:
                    case_id = item['id']
                    if case_id not in rows:
                        log = (directory / 'worker.log').relative_to(root)
                        rows[case_id] = {'case_id': case_id, 'status': 'ERROR', 'log_path': str(log),
                                         'reason': f'worker exited {code} without a case result'}
                print(f'{name} {directory.name} finished {len(shard)} cases', flush=True)
        finally:
            for process, _, _ in jobs:
                _stop_launch(process)
    if retry_startup:
        failed_startup = [
            item for item in cases
            if rows[item['id']]['status'] == 'ERROR' and not rows[item['id']].get('end_to_end_wall_s')
        ]
        if failed_startup:
            print(f'{name}: retrying {len(failed_startup)} cases whose instruction was never sent', flush=True)
            rows.update(_run_phase(root, f'{name}-startup-retry', failed_startup, config_file, assets, 1,
                                   retry_startup=False))
    _write_csv(root / f'{name}_results.csv', CASE_FIELDS, (rows[item['id']] for item in cases))
    return rows


def _load_sources(paths, load_floor):
    sources = []
    for path in paths:
        data = _read_json(path)
        resolved = resolve_suite(data, load_floor)
        for raw, case in zip(data['cases'], resolved):
            case_id = f'source-{len(sources) + 1:04d}'
            sources.append(SourceCase(path.stem, case.id, {**raw, 'id': case_id}, replace(case, id=case_id)))
    return sources


def _run_study(paths, config, settings, output, assets):
    from rcpt_common.floor_map import load_floor_map

    from .metamorphic import RELATIONS, Inapplicable, calibrate, compare_escort, evaluate_pair, make_followup, read_path
    from .mr_geometry import PlacementMap
    from .sites import load_site

    @lru_cache(maxsize=None)
    def load_floor(map_name):
        return load_floor_map(load_site(map_name).places)

    @lru_cache(maxsize=None)
    def placement_map(map_name):
        return PlacementMap.load(load_site(map_name), load_floor(map_name))

    sources = _load_sources(paths, load_floor)
    output.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    root = Path(mkdtemp(dir=output, prefix=f'{timestamp}-mr-'))
    display = Path(os.environ.get('RCPT_RUN_DISPLAY_ROOT', str(output))) / root.name
    print(f'Study directory: {display}', flush=True)
    config_file = root / 'run-config.json'
    _write_json(config_file, asdict(replace(config, record_trajectory=True)))
    _write_json(root / 'study-config.json', asdict(settings))
    control_cases = defaultdict(list)
    source_cases = []
    for source in sources:
        source_cases.append(source.raw)
        for repetition in range(settings.calibration_repeats):
            control = {**source.raw, 'id': f'{source.case.id}-control-{repetition + 1}'}
            source_cases.append(control)
            control_cases[source.case.id].append(control['id'])
    _write_json(root / 'sources.json', {'cases': [source.raw for source in sources]})
    baseline = _run_phase(root, 'baseline', source_cases, config_file, assets, settings.workers)

    @lru_cache(maxsize=None)
    def path_from_baseline(case_id):
        return read_path(root, baseline[case_id])

    control_deltas = defaultdict(list)
    for source in sources:
        src = baseline[source.case.id]
        if src['status'] != 'PASS' or src.get('motion_outcome') != 'arrived':
            continue
        for control_id in control_cases[source.case.id]:
            control = baseline[control_id]
            if control['status'] == 'PASS' and control.get('motion_outcome') == 'arrived':
                try:
                    delta = compare_escort(path_from_baseline(source.case.id), path_from_baseline(control_id),
                                           src, control)
                    control_deltas[source.case.map].append(delta)
                except (KeyError, OSError, ValueError):
                    pass  # a missing or partial trace is unusable for calibration
    thresholds = {name: calibrate(control_deltas[name], settings) for name in sorted({s.case.map for s in sources})}
    _write_json(root / 'calibration.json', {'thresholds': thresholds, 'observed_deltas': control_deltas})
    for name, result in thresholds.items():
        print(f"{name}: calibrated with {result['control_pairs']} control pairs, "
              f"{result['path_tolerance_m']:.3f} m and {result['time_tolerance_s']:.3f} s", flush=True)

    followups, pairs = [], []
    for source in sources:
        case = source.case
        src = baseline[case.id]
        goal = case.destination or src.get('validated_destination', '')
        for relation in RELATIONS:
            pair = {'source_suite': source.suite, 'source_case_id': source.original_id,
                    'source_run_id': case.id, 'relation': relation, 'map': case.map,
                    'source_case_status': src['status'], 'source_goal': goal,
                    'source_trajectory': src.get('trajectory_path', ''), 'source_arrival_s': src.get('arrival_sim_s', ''),
                    'verdict': '', 'reason': ''}
            pairs.append((pair, source))
            try:
                if src['status'] == 'ERROR':
                    raise RuntimeError(f"source error: {src.get('reason', '')}")
                intended = goal and src.get('validated_action') == 'escort' and src.get('validated_destination') == goal
                if case.goal is None or not intended or (relation != 'MR4' and src['status'] != 'PASS'):
                    raise Inapplicable('the source did not provide a usable escort to the intended goal')
                on_geometry = relation in ('MR2', 'MR3')
                floor = load_floor(case.map)
                followup, obstacle = make_followup(
                    relation, source.raw, case, floor, goal,
                    path_from_baseline(case.id) if on_geometry else None,
                    placement_map(case.map) if on_geometry else None, settings,
                )
                if obstacle:
                    pair.update(object_x_m=obstacle['x_m'], object_y_m=obstacle['y_m'],
                                object_radius_m=obstacle['radius_m'])
                pair['followup_case_id'] = followup['id']
                followups.append(followup)
            except Inapplicable as exc:
                pair.update(verdict='INAPPLICABLE', reason=str(exc))
            except (OSError, ValueError, KeyError, RuntimeError) as exc:
                pair.update(verdict='ERROR', reason=str(exc))

    _write_json(root / 'followups.json', {'cases': followups})
    if followups:
        resolve_suite({'cases': followups}, load_floor)
    outcomes = _run_phase(root, 'followup', followups, config_file, assets, settings.workers)
    for pair, source in pairs:
        followup_id = pair.get('followup_case_id')
        if not followup_id:
            continue
        follow = outcomes[followup_id]
        pair['followup_trajectory'] = follow.get('trajectory_path', '')
        relation = pair['relation']
        path_comparison = relation != 'MR4' and follow['status'] == 'PASS'
        try:
            obstacle = None
            if relation == 'MR3':
                obstacle = {key: pair[f'object_{key}'] for key in ('x_m', 'y_m', 'radius_m')}
            pair.update(evaluate_pair(
                relation, baseline[source.case.id], follow, floor=load_floor(source.case.map),
                source_goal=pair['source_goal'], settings=settings, threshold=thresholds[source.case.map],
                source_path=path_from_baseline(source.case.id) if path_comparison else None,
                follow_path=read_path(root, follow) if path_comparison else None, obstacle=obstacle,
            ))
        except (OSError, KeyError, ValueError) as exc:
            pair.update(verdict='ERROR', reason=f'cannot compare the recorded runs: {exc}')

    report = [row for row, _ in pairs]
    _write_csv(root / 'mr_results.csv', PAIR_FIELDS, report)
    by_relation = {name: dict(Counter(row['verdict'] for row in report if row['relation'] == name)) for name in RELATIONS}
    _write_json(root / 'summary.json', {
        'source_cases': len(sources), 'source_passes': sum(baseline[s.case.id]['status'] == 'PASS' for s in sources),
        'control_cases': len(source_cases) - len(sources), 'followup_cases': len(followups), 'relations': by_relation,
    })
    for relation, results in by_relation.items():
        print(relation, results, flush=True)
    print(f'Paired results: {display / "mr_results.csv"}', flush=True)
    return int(any(row['verdict'] in ('VIOLATION', 'ERROR') for row in report))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sources', nargs='+', type=Path, help='JSON source suites')
    parser.add_argument('--config', type=Path, required=True, help='harness run configuration')
    parser.add_argument('--study', type=Path, required=True, help='placement and calibration settings')
    parser.add_argument('--docker-workspace', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--output-dir', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--g1-root', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--fidelity', choices=('legacy', 'low', 'high'))
    parser.add_argument('--fidelity-config', default='')
    parser.add_argument('--sensor-seed', type=int)
    args = parser.parse_args(argv)
    workspace = args.docker_workspace or Path.cwd()
    try:
        args.config = args.config.expanduser().resolve()
        args.study = args.study.expanduser().resolve()
        args.sources = [path.expanduser().resolve() for path in args.sources]
        for path in (args.config, args.study, *args.sources):
            if not path.is_file():
                raise ValueError(f'expected a JSON file at {path}')
        config = load_config(args.config)
        overrides = {}
        if args.fidelity is not None:
            overrides['fidelity'] = args.fidelity
            overrides['localization_mode'] = 'legacy'
        if args.fidelity_config:
            overrides['fidelity_config'] = args.fidelity_config
        if args.sensor_seed is not None:
            if args.sensor_seed < 0:
                raise ValueError('--sensor-seed must be a nonnegative integer')
            overrides['sensor_seed'] = args.sensor_seed
        if overrides:
            from rcpt_common.fidelity import resolve_fidelity
            config = replace(config, **overrides)
            resolve_fidelity(config.fidelity, config.robot, localization_mode=config.localization_mode)
        output = (args.output_dir or workspace / Path(config.output_dir).expanduser()).resolve()
        assets = (args.g1_root or workspace / Path(config.g1_root).expanduser()).resolve() if config.robot == 'g1' else None
        if args.docker_workspace:
            _dock(args, config, output, assets)
        from .metamorphic import parse_settings

        return _run_study(args.sources, config, parse_settings(_read_json(args.study)), output, assets)
    except (ValueError, OSError) as exc:
        print(f'Study error — {exc}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print('Study interrupted. Individual results are in the study directory.', file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
