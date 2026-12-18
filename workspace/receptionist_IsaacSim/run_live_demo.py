"""Run the live Isaac Sim crossing and the existing text console together."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import mkdtemp
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.signals import SignalHandlerOptions

from rcpt_common.floor_map import load_floor_map
from rcpt_isaacsim.avatars import DEFAULT_AVATAR
from rcpt_isaacsim.case_runner import CaseObserver, _stop_launch
from rcpt_isaacsim.sites import load_site
from rcpt_isaacsim.suite import RunConfig, resolve_suite


def stop_console(process):
    if process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def wait_for_simulator(case, launch, robot, *, require_nav2=True, require_safety=True):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        observer = CaseObserver(case, RunConfig(robot=robot, case_timeout_wall_s=1000.), launch)
        try:
            observer._wait_simulator(timeout=900., require_nav2=require_nav2, require_safety=require_safety)
        finally:
            observer.destroy_node()
    finally:
        rclpy.try_shutdown()


def report_video(path):
    if path.is_file():
        print(f'Video saved: {path}', flush=True)
    else:
        print('No video was saved. Check isaac.log in the run directory.', file=sys.stderr, flush=True)


def run_game(args, case, run_dir):
    from rcpt_isaacsim.world import IsaacWorld

    site = load_site(case.map)
    world = IsaacWorld(case.start, site.obstacle_xy, case.pedestrians, case.objects,
                       robot=args.robot, game_controls=True, output=run_dir)
    print('↑/↓ avanzar y retroceder · ←/→ girar · Espacio acelerar · Ctrl+C salir', flush=True)
    deadline = time.monotonic()
    try:
        while world.step((0., 0., 0.)) is not False:
            now = time.monotonic()
            deadline = max(deadline + world.dt, now - .25)
            time.sleep(max(0., deadline - now))
    finally:
        world.close()
        if world.recording_video:
            report_video(run_dir / 'isaacsim.mp4')
    return 0


def run(args):
    workspace = Path(__file__).resolve().parent
    suite = json.loads((workspace / 'suites/mainfloor-pedestrian-crossing.json').read_text(encoding='utf-8'))
    if args.scenario == 'hall':
        suite = {'cases': [{
            'id': 'hall-reception-nav', 'map': 'hall_mu', 'start': {'place': 'start'},
            'instruction': 'Robot llévame al baño',
            'oracle': {'goal': {'place': 'restroom'}, 'xy_tolerance_m': .6,
                       'min_arrival_s': 0, 'max_arrival_s': 240},
        }]}
    pedestrians = suite['cases'][0].get('pedestrians', [])
    for person in pedestrians:
        person.setdefault('avatar', DEFAULT_AVATAR)
    case, = resolve_suite(suite, lambda site: load_floor_map(load_site(site).places))

    args.runs.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix='live-demo-', dir=args.runs.resolve()))
    people_path = run_dir / 'pedestrians.json'
    people_path.write_text(json.dumps(pedestrians, indent=2) + '\n', encoding='utf-8')
    log_path = run_dir / 'launch.log'
    if args.game_controls:
        return run_game(args, case, run_dir)
    print(f'Simulator log: {log_path}', flush=True)

    os.environ.setdefault('ROS_DOMAIN_ID', '43')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_LOG_DIR', str(run_dir / 'ros'))
    launch_command = [
        'ros2', 'launch', str(workspace / 'isaacsim.launch.py'),
        f'site:={case.map}', f'start_pose:={json.dumps(case.start, separators=(",", ":"))}',
        f'pedestrians_file:={people_path}', f'robot:={args.robot}',
        f'fidelity:={args.fidelity}',
        f'sensor_seed:={args.sensor_seed}',
        f'localization_initial_pose:={json.dumps(case.start)}',
        f'localization_log:={run_dir / "localization.csv"}',
        f'report_file:={run_dir / "contacts.json"}',
        f'controller:={"alpamayo" if args.alpamayo else "nav2"}',
    ]
    if args.fidelity_config:
        launch_command.append(f'fidelity_config:={args.fidelity_config}')
    launch_command.append(f'localization_map:={args.localization_map}')
    if args.alpamayo:
        launch_command.append(f'safety_shield:={str(args.safety_shield).lower()}')
        if os.environ.get('RCPT_ALPAMAYO_MODEL'):
            launch_command.append(f'alpamayo_model:={os.environ["RCPT_ALPAMAYO_MODEL"]}')
        if os.environ.get('RCPT_ALPAMAYO_URL'):
            launch_command.append(f'alpamayo_url:={os.environ["RCPT_ALPAMAYO_URL"]}')
        if os.environ.get('RCPT_ALPAMAYO_DEVICE'):
            launch_command.append(f'alpamayo_device:={os.environ["RCPT_ALPAMAYO_DEVICE"]}')
        if os.environ.get('RCPT_ALPAMAYO_DTYPE'):
            launch_command.append(f'alpamayo_dtype:={os.environ["RCPT_ALPAMAYO_DTYPE"]}')
    console_command = Path(get_package_prefix('rcpt_bringup')) / 'lib/rcpt_bringup/demo_cli'
    with ExitStack() as stack:
        log = stack.enter_context(log_path.open('w', encoding='utf-8'))
        if os.environ.get('RCPT_ISAAC_FFMPEG'):
            stack.callback(report_video, run_dir / 'isaacsim.mp4')
        launch = subprocess.Popen(launch_command, cwd=run_dir, stdout=log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        stack.callback(_stop_launch, launch)
        if args.alpamayo:
            mode_label = 'Alpamayo + LiDAR safety shield' if args.safety_shield else 'Alpamayo (pure vision, no LiDAR)'
            print(f'Waiting for the simulator and {mode_label}…', flush=True)
        else:
            print('Waiting for the simulator and Nav2…', flush=True)
        wait_for_simulator(case, launch, args.robot, require_nav2=not args.alpamayo,
                           require_safety=(not args.alpamayo) or args.safety_shield)
        print(f'Type “{case.instruction}” at the prompt. Press Ctrl+C to stop the demo.', flush=True)
        console = subprocess.Popen([str(console_command), '--lang', 'es', '--ros-args', '-p', 'use_sim_time:=true'])
        stack.callback(stop_console, console)
        while console.poll() is None:
            if launch.poll() is not None:
                raise RuntimeError('The simulator or viewer exited')
            time.sleep(0.2)
        return console.returncode


def interrupted(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', choices=('g1', 'go2'), default='g1')
    parser.add_argument('--fidelity', choices=('legacy', 'low', 'high'), default='legacy')
    parser.add_argument('--sensor-seed', type=int, default=0)
    parser.add_argument('--fidelity-config', default='')
    parser.add_argument('--localization-map', default='auto')
    parser.add_argument('--runs', type=Path, required=True)
    parser.add_argument('--scenario', choices=('university', 'hall'), default='university')
    parser.add_argument('--game-controls', action='store_true')
    parser.add_argument('--alpamayo', action='store_true')
    parser.add_argument('--safety-shield', action='store_true')
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, interrupted)
    try:
        return run(args)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError) as exc:
        print(f'{exc}. Check the simulator log shown above.', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
