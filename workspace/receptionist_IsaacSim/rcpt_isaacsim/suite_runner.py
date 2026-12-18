"""Run a JSON suite and write a CSV of the observed outcomes."""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import random
import sys
from tempfile import mkdtemp
from urllib.request import urlopen

from .avatars import AVATARS
from .suite import Case, RunConfig, load_config, load_suite

FIELDS = (
    'case_id', 'map', 'robot', 'nlu_backend', 'active_nlu_backend', 'instruction', 'start_x_m', 'start_y_m', 'start_yaw_deg',
    'object_count', 'pedestrian_count', 'pedestrians_completed',
    'goal_place', 'forbidden_goal', 'goal_x_m', 'goal_y_m', 'goal_yaw_deg', 'xy_tolerance_m', 'yaw_tolerance_deg',
    'estimated_route_m', 'min_arrival_s', 'max_arrival_s', 'nlu_action', 'nlu_destination', 'validated_action',
    'validated_destination', 'dispatched_destinations', 'escort_status', 'motion_outcome', 'dialogue_reply',
    'final_x_m', 'final_y_m', 'final_yaw_deg', 'xy_error_m', 'max_displacement_m',
    'escort_started_sim_s', 'escort_finished_sim_s',
    'arrival_sim_s', 'nlu_wall_s', 'end_to_end_wall_s', 'contact_steps', 'keepout_samples',
    'min_clearance_m', 'min_clearance_sim_s',
    'status', 'reason', 'log_path', 'trajectory_path', 'video_path', 'video_error',
    'max_contact_steps', 'contact_violation', 'first_contact_sim_s', 'first_contact_entity', 'first_contact_type',
    'contacts_by_entity', 'required_pedestrian_completions', 'completed_pedestrian_ids', 'simulation_report_path',
)


def _preflight(config: RunConfig):
    if config.robot not in ('g1', 'go2') or config.video != 'off':
        raise ValueError('Isaac Sim validation supports G1 and Go2 and writes metrics. Use the live launcher for video.')
    if config.nlu_backend != 'rule':
        endpoint = config.llama_url.rstrip('/') + '/health'
        try:
            with urlopen(endpoint, timeout=min(5.0, config.case_timeout_wall_s)):
                pass
        except OSError as exc:
            raise RuntimeError(f'SLM is not ready at {endpoint} ({exc})') from exc


def _metadata(case: Case, config: RunConfig):
    x, y, yaw = case.goal if case.goal is not None else (None, None, None)
    return {
        'case_id': case.id, 'map': case.map, 'robot': config.robot, 'nlu_backend': config.nlu_backend,
        'instruction': case.instruction, 'start_x_m': case.start[0], 'start_y_m': case.start[1],
        'object_count': len(case.objects), 'pedestrian_count': len(case.pedestrians),
        'start_yaw_deg': math.degrees(case.start[2]), 'goal_place': case.destination,
        'forbidden_goal': case.forbidden_destination, 'goal_x_m': x, 'goal_y_m': y,
        'goal_yaw_deg': math.degrees(yaw) if yaw is not None else None,
        'xy_tolerance_m': case.xy_tolerance_m, 'yaw_tolerance_deg': case.yaw_tolerance_deg,
        'estimated_route_m': case.estimated_route_m,
        'min_arrival_s': case.min_arrival_s, 'max_arrival_s': case.max_arrival_s,
        'max_contact_steps': case.max_contact_steps,
        'required_pedestrian_completions': json.dumps(case.required_pedestrian_completions),
    }


def _run_case(case, config, run_dir, video_path=None):
    from .case_runner import run_case

    log_path = run_dir / 'logs' / f'{case.id}.log'
    trajectory = run_dir / 'trajectories' / f'{case.id}.csv' if config.record_trajectory else None
    return {'log_path': str(log_path.relative_to(run_dir)), **run_case(
        case, config, log_path, trajectory, video_path=video_path)}


def _run_suite(suite: Path, config: RunConfig, output: Path, domain_id: int | None,
               case_id: str | None = None, video_path: Path | None = None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rcpt_common.floor_map import load_floor_map

    from .sites import load_site

    cases = load_suite(suite, lambda name: load_floor_map(load_site(name).places))
    if case_id is not None:
        cases = [case for case in cases if case.id == case_id]
        if not cases:
            raise ValueError(f'unknown case id: {case_id}')
    if video_path is not None and len(cases) != 1:
        raise ValueError('--video-path requires a single case')
    output.mkdir(parents=True, exist_ok=True)
    now = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    run_dir = Path(mkdtemp(dir=output, prefix=f'{now}-'))
    (run_dir / 'logs').mkdir()
    manifest = {'suite_file': suite.name, 'config': asdict(config), 'resolved_cases': [asdict(case) for case in cases]}
    avatar_ids = {person.avatar for case in cases for person in case.pedestrians if person.avatar}
    if avatar_ids:
        manifest['avatar_assets'] = {name: asdict(AVATARS[name]) for name in sorted(avatar_ids)}
    (run_dir / 'run.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    display_root = Path(os.environ.get('RCPT_RUN_DISPLAY_ROOT', str(output)))
    print(f'Results file: {display_root / run_dir.name / "results.csv"}', flush=True)

    preflight_error = ''
    try:
        _preflight(config)
    except (RuntimeError, OSError, ImportError) as exc:
        preflight_error = str(exc)
    if not preflight_error:
        os.environ['ROS_DOMAIN_ID'] = str(random.randrange(60, 101) if domain_id is None else domain_id)
        if 'NetworkInterface' not in os.environ.get('CYCLONEDDS_URI', ''):
            os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)

    failures = 0
    try:
        with (run_dir / 'results.csv').open('w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            stream.flush()
            for case in cases:
                print(f'Running {case.id} on {case.map}', flush=True)
                row = _metadata(case, config)
                if preflight_error:
                    row.update(status='ERROR', reason=preflight_error)
                else:
                    try:
                        row.update(_run_case(case, config, run_dir, video_path))
                    except (OSError, RuntimeError) as exc:
                        row.update(status='ERROR', reason=str(exc))
                writer.writerow(row)
                stream.flush()
                reason = f' — {row["reason"]}' if row['reason'] else ''
                print(f'{row["status"]} {case.id}{reason}', flush=True)
                if row.get('video_error'):
                    print(f'Video error for {case.id} — {row["video_error"]}', flush=True)
                failures += row['status'] != 'PASS' or bool(row.get('video_error'))
    finally:
        if not preflight_error:
            rclpy.try_shutdown()
    return int(failures > 0)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path, help='JSON suite file')
    root = Path(__file__).resolve().parents[1]
    parser.add_argument('--robot', choices=('g1', 'go2'))
    parser.add_argument('--fidelity', choices=('legacy', 'low', 'high'))
    parser.add_argument('--fidelity-config', default='')
    parser.add_argument('--sensor-seed', type=int)
    parser.add_argument('--record-sensors', action='store_true')
    parser.add_argument('--config', type=Path, default=root / 'validation.json')
    parser.add_argument('--output-dir', type=Path, default=root / 'runs')
    parser.add_argument('--ros-domain-id', type=int)
    parser.add_argument('--case-id')
    parser.add_argument('--video-path', type=Path)
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        overrides = {}
        if args.robot:
            overrides['robot'] = args.robot
        if args.fidelity is not None:
            overrides['fidelity'] = args.fidelity
            overrides['localization_mode'] = 'legacy'
        if args.fidelity_config:
            overrides['fidelity_config'] = args.fidelity_config
        if args.sensor_seed is not None:
            if args.sensor_seed < 0:
                raise ValueError('--sensor-seed must be a nonnegative integer')
            overrides['sensor_seed'] = args.sensor_seed
        if args.record_sensors:
            overrides['record_sensors'] = True
        if overrides:
            from rcpt_common.fidelity import resolve_fidelity
            config = replace(config, **overrides)
            resolve_fidelity(config.fidelity, config.robot, localization_mode=config.localization_mode)
        return _run_suite(args.suite.resolve(), config, args.output_dir.resolve(),
                          args.ros_domain_id, args.case_id, args.video_path)
    except (ValueError, OSError) as exc:
        print(f'Suite error — {exc}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print('Suite interrupted. Completed results are in the run directory.', file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
