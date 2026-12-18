"""Run a JSON suite and write a CSV of the observed outcomes."""

from __future__ import annotations

import argparse
from contextlib import nullcontext
import csv
from dataclasses import asdict, replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory, mkdtemp
from urllib.request import urlopen

from .avatars import AVATARS, AVATAR_ROOT_ENV, docker_avatar_options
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
    'min_pedestrian_clearance_m', 'pedestrian_stats', 'moving_pedestrian_contact_steps',
)


def _dock(args, config: RunConfig, output: Path, g1_root: Path | None):
    """Give the container only the specific inputs, writable output and optional assets."""
    output.mkdir(parents=True, exist_ok=True)
    image = 'receptionist-mujoco:g1' if config.robot in ('g1', 'go2') else 'receptionist-mujoco:humble'
    command = ['docker', 'run', '--rm', '--init', '--pull=never', '--user', f'{os.getuid()}:{os.getgid()}',
               '--env', 'HOME=/tmp', '--env', f'RCPT_RUN_DISPLAY_ROOT={output}', '--network',
               'none' if config.nlu_backend == 'rule' else 'bridge']
    if sys.platform == 'linux' and config.nlu_backend != 'rule':
        command.extend(['--add-host', 'host.docker.internal:host-gateway'])
    for source, target in ((args.suite, '/inputs/suite.json'), (args.config, '/inputs/config.json')):
        if not source.is_file():
            raise ValueError(f'expected a JSON file at {source}')
        command.extend(['--mount', f'type=bind,source={source},target={target},readonly'])
    command.extend(['--mount', f'type=bind,source={output},target=/runs'])
    command.extend(docker_avatar_options(args.docker_workspace, config.avatar_root, config.video))
    if g1_root:
        if not g1_root.is_dir():
            raise ValueError(f'cannot find the Unitree RL Gym assets at {g1_root}')
        command.extend(['--mount', f'type=bind,source={g1_root},target=/unitree_rl_gym,readonly'])
    if any(case.get('map') == 'hall_mu' for case in json.loads(args.suite.read_text()).get('cases', [])):
        hall = args.docker_workspace.parent / 'environments/hall_mu'
        if not (hall / 'navigation/hall.launch.py').is_file():
            raise FileNotFoundError(hall)
        target = '/opt/environments/hall_mu'
        command.extend(['--mount', f'type=bind,source={hall},target={target},readonly',
                        '--env', f'RCPT_HALL_ROOT={target}'])
    command.extend([image, 'ros2', 'run', 'rcpt_mujoco', 'run_suite', '/inputs/suite.json',
                    '--config', '/inputs/config.json', '--output-dir', '/runs'])
    if g1_root:
        command.extend(['--g1-root', '/unitree_rl_gym'])
    os.execvp('docker', command)


def _preflight(config: RunConfig, g1_root: Path | None):
    if config.robot == 'g1':
        if not g1_root:
            raise FileNotFoundError('Articulated G1 requires g1_root (Unitree RL Gym assets with motion.pt)')
        from .embodiment import verify_g1_assets
        verify_g1_assets(g1_root)
    elif g1_root:
        from .embodiment import verify_g1_assets
        verify_g1_assets(g1_root)
    if config.video != 'off' and not shutil.which('ffmpeg'):
        raise RuntimeError('FFmpeg is required when video is enabled')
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


def _video(trace: Path, run_dir: Path, case_id: str, avatar_root: Path, *,
           output: Path | None = None, show_progress=False):
    log_path = run_dir / 'logs' / f'{case_id}.video.log'
    output = output if output is not None else run_dir / 'videos' / f'{case_id}.mp4'
    if not (trace / 'state.jsonl').is_file():
        return {'video_error': 'no simulator state was recorded'}
    env = os.environ.copy()
    backends = [env.get('MUJOCO_GL', 'osmesa' if sys.platform == 'linux' else 'cgl')]
    if show_progress and sys.platform == 'linux' and 'MUJOCO_GL' not in env:
        backends = ['egl', 'osmesa']
    command = [sys.executable, '-m', 'rcpt_mujoco.video', str(trace), str(output),
               '--avatar-root', str(avatar_root)]
    if show_progress:
        command.append('--progress')

    with log_path.open('w', encoding='utf-8') as log:
        for backend in backends:
            env['MUJOCO_GL'] = backend
            print(f'MuJoCo render backend: {backend}', file=log, flush=True)
            if show_progress:
                with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                      env=env, text=True) as process:
                    for line in process.stdout:
                        log.write(line)
                        log.flush()
                        if line.startswith(('Renderizando vídeo', 'Vídeo ')):
                            print(line, end='', flush=True)
                    code = process.wait()
            else:
                code = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, env=env).returncode
            if code == 0 and output.is_file() and output.stat().st_size > 0:
                return {'video_path': str(output.relative_to(run_dir))}
            if show_progress and backend != backends[-1]:
                print('El render con EGL falló. Reintentando con OSMesa…', flush=True)
    return {'video_error': f'render failed (see {log_path.relative_to(run_dir)})'}


def _run_case(case, config, run_dir, g1_root, avatar_root, trace_dir=None, trace_fps=None):
    from .case_runner import run_case

    log_path = run_dir / 'logs' / f'{case.id}.log'
    trajectory = run_dir / 'trajectories' / f'{case.id}.csv' if config.record_trajectory else None
    row = {'log_path': str(log_path.relative_to(run_dir))}
    recording = (TemporaryDirectory(dir=run_dir, prefix='.trace-') if config.video != 'off'
                 else nullcontext(trace_dir))
    with recording as trace:
        row.update(run_case(case, config, log_path, str(g1_root) if g1_root else '', str(trace) if trace else '',
                            trajectory, trace_fps=trace_fps))
        if config.video == 'all' or (config.video == 'failures' and row['status'] != 'PASS'):
            try:
                row.update(_video(Path(trace), run_dir, case.id, avatar_root))
            except OSError as exc:
                row['video_error'] = str(exc)
    return row


def _run_suite(suite: Path, config: RunConfig, output: Path, g1_root: Path | None,
               avatar_root: Path, domain_id: int | None = None, *, case_id=None,
               trace_dir=None, trace_fps=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rcpt_common.floor_map import load_floor_map

    from .sites import load_site

    cases = load_suite(suite, lambda name: load_floor_map(load_site(name).places))
    if case_id is not None:
        cases = [case for case in cases if case.id == case_id]
        if not cases:
            raise ValueError(f'unknown case id: {case_id}')
    if trace_dir is not None and (len(cases) != 1 or config.video != 'off'):
        raise ValueError('--trace-dir requires one case and config.video=off')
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
        _preflight(config, g1_root)
    except (RuntimeError, OSError, ImportError) as exc:
        preflight_error = str(exc)
    if not preflight_error:
        os.environ['ROS_DOMAIN_ID'] = str(random.randrange(60, 101) if domain_id is None else domain_id)
        # Cyclone refuses ROS_LOCALHOST_ONLY on top of a configured interface (the receptionist box binds it to
        # $ROBOT_IFACE, `lo` for simulation): "rmw_create_node: failed to create domain".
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
                        row.update(_run_case(case, config, run_dir, g1_root, avatar_root, trace_dir, trace_fps))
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
    parser.add_argument('--config', type=Path, help='run settings (default config/harness.json)')
    parser.add_argument('--docker-workspace', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--output-dir', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--g1-root', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--ros-domain-id', type=int, help=argparse.SUPPRESS)
    parser.add_argument('--case-id')
    parser.add_argument('--fidelity', choices=('legacy', 'low', 'high'))
    parser.add_argument('--fidelity-config', default='')
    parser.add_argument('--sensor-seed', type=int)
    parser.add_argument('--record-sensors', action='store_true')
    parser.add_argument('--trace-dir', type=Path, help='retain the replay trace of a single case')
    parser.add_argument('--trace-fps', type=int)
    args = parser.parse_args(argv)
    workspace = args.docker_workspace or Path.cwd()
    args.suite = args.suite.expanduser().resolve()
    args.config = (args.config or workspace / 'config/harness.json').expanduser().resolve()
    try:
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
        if args.record_sensors:
            overrides['record_sensors'] = True
        if overrides:
            from rcpt_common.fidelity import resolve_fidelity
            config = replace(config, **overrides)
            resolve_fidelity(config.fidelity, config.robot, localization_mode=config.localization_mode)
        output = args.output_dir or workspace / Path(config.output_dir).expanduser()
        g1_root = None
        if config.robot == 'g1':
            g1_root = (args.g1_root or workspace / Path(config.g1_root).expanduser()).resolve()
        if args.docker_workspace:
            if args.case_id or args.trace_dir or args.trace_fps is not None:
                raise ValueError('--case-id and replay trace options require the native runner')
            _dock(args, config, output.resolve(), g1_root)
        avatar_root = (workspace / Path(os.environ.get(AVATAR_ROOT_ENV, config.avatar_root)).expanduser()).resolve()
        return _run_suite(args.suite, config, output.resolve(), g1_root, avatar_root, args.ros_domain_id,
                          case_id=args.case_id, trace_dir=args.trace_dir.resolve() if args.trace_dir else None,
                          trace_fps=args.trace_fps)
    except (ValueError, OSError) as exc:
        print(f'Suite error — {exc}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print('Suite interrupted. Completed results are in the run directory.', file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
