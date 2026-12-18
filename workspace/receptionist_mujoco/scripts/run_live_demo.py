"""Run the live MuJoCo crossing and the existing text console together."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory, mkdtemp
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.signals import SignalHandlerOptions

from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.avatars import DEFAULT_AVATAR
from rcpt_mujoco.case_runner import CaseObserver, _stop_launch
from rcpt_mujoco.sites import load_site
from rcpt_mujoco.suite import RunConfig, resolve_suite


def start_browser_viewer(stack, log, *, interactive=False):
    # VNC stays inside the container. Only its web client is published on the host loopback.
    vnc = ['x11vnc', '-localhost', '-nopw', '-forever', '-shared', '-rfbport', '5900']
    if not interactive:
        vnc.append('-viewonly')
    commands = (
        vnc,
        ['websockify', '--web=/usr/share/novnc', '6080', '127.0.0.1:5900'],
    )
    services = []
    for command in commands:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        stack.callback(_stop_launch, process)
        services.append(process)
    port = os.environ.get('RCPT_VIEWER_PORT', '6080')
    print(f'Open the live viewer at http://127.0.0.1:{port}/vnc.html?autoconnect=1&resize=scale&reconnect=1',
          flush=True)
    return services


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
        observer = CaseObserver(case, RunConfig(robot=robot), launch)
        try:
            observer._wait_simulator(require_nav2=require_nav2, require_safety=require_safety)
        finally:
            observer.destroy_node()
    finally:
        rclpy.try_shutdown()


def save_video(trace, avatar_root, browser):
    state = trace / 'state.jsonl'
    if not state.is_file() or state.stat().st_size == 0:
        return
    output = trace.parent / 'mujoco.mp4'
    log_path = trace.parent / 'video.log'
    env = dict(os.environ, MUJOCO_GL='osmesa' if browser else 'glfw')
    command = [
        sys.executable, '-m', 'rcpt_mujoco.video', str(trace), str(output),
        '--avatar-root', str(avatar_root), '--camera', 'rear', '--resolution', '1920', '1080',
    ]
    print('Rendering the MuJoCo recording…', flush=True)
    with log_path.open('w', encoding='utf-8') as log:
        result = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, check=False)
    if result.returncode or not output.is_file():
        print(f'MuJoCo video could not be saved. See {log_path}. The trace is in {trace}.',
              file=sys.stderr, flush=True)
    else:
        print(f'Video saved: {output}', flush=True)


def run_game(stack, args, case, site, trace, avatar_root, g1_root):
    from ament_index_python.packages import get_package_share_directory
    from rcpt_mujoco.game_viewer import drive_viewer
    from rcpt_mujoco.g1 import G1World, MODEL as G1_MODEL
    from rcpt_mujoco.go2 import Go2World
    from rcpt_mujoco.go2_control import MODEL as GO2_MODEL
    from rcpt_mujoco.live_viewer import VisualScene
    from rcpt_mujoco.scene import write_scene
    from rcpt_mujoco.video import TraceRecorder

    share = Path(get_package_share_directory('rcpt_mujoco'))
    output = Path(stack.enter_context(TemporaryDirectory(prefix='university-mujoco-')))
    go2 = args.robot == 'go2'
    scene, _ = write_scene(load_floor_map(site.places), share / 'scenes/planar_g1.xml', output,
                           g1_model=None if go2 else g1_root / G1_MODEL,
                           robot_model=share / GO2_MODEL if go2 else None,
                           nav_map=site.nav_map, layout=site.layout, objects=case.objects,
                           pedestrians=case.pedestrians)
    if go2:
        world = Go2World(scene, case.start, site.obstacle_xy, share, pedestrians=case.pedestrians)
    else:
        world = G1World(scene, case.start, site.obstacle_xy, g1_root, pedestrians=case.pedestrians)
    visual = VisualScene(world, scene, case.pedestrians, avatar_root, fps=30)
    recorder = TraceRecorder(trace, scene, world, pedestrians=case.pedestrians, fps=30)
    stack.callback(recorder.close)

    def advance(velocity):
        for _ in range(2):
            if go2:
                world.step(velocity, manual=True)
            else:
                world.step(velocity)
            recorder.capture(world)

    drive_viewer(visual.model, visual.data, advance, None, args.robot, False, hall=False,
                 sync=lambda: visual.sync(world))
    return 0


def run(args):
    if shutil.which('ffmpeg') is None:
        raise RuntimeError('Install FFmpeg in the simulation environment to save the MuJoCo video.')
    workspace = Path(__file__).resolve().parents[1]
    suite = json.loads((workspace / 'suites/mainfloor-pedestrian-crossing.json').read_text(encoding='utf-8'))
    pedestrians = suite['cases'][0]['pedestrians']
    for person in pedestrians:
        person.setdefault('avatar', DEFAULT_AVATAR)
    case, = resolve_suite(suite, lambda site: load_floor_map(load_site(site).places))

    args.runs.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix='live-demo-', dir=args.runs.resolve()))
    trace = run_dir / 'trace'
    avatar_root = workspace / 'assets/avatars'
    g1_root = workspace / 'assets/unitree_rl_gym'
    people_path = run_dir / 'pedestrians.json'
    people_path.write_text(json.dumps(pedestrians, indent=2) + '\n', encoding='utf-8')
    log_path = run_dir / 'launch.log'
    print(f'Simulator log: {log_path}', flush=True)

    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_LOG_DIR', str(run_dir / 'ros'))
    os.environ.pop('MUJOCO_GL', None)
    launch_command = [
        'ros2', 'launch', 'rcpt_mujoco', 'mujoco.launch.py',
        f'site:={case.map}', f'start_pose:={json.dumps(case.start, separators=(",", ":"))}',
        f'avatar_root:={avatar_root}', f'pedestrians_file:={people_path}', f'robot:={args.robot}', f'trace_dir:={trace}',
        'trace_fps:=30', f'depth_camera:={str(args.robot == "g1").lower()}', 'viewer:=true', 'viewer_camera:=rear',
        f'fidelity:={args.fidelity}',
        f'sensor_seed:={args.sensor_seed}',
        f'localization_initial_pose:={json.dumps(case.start)}',
        f'localization_log:={run_dir / "localization.csv"}',
        f'report_file:={run_dir / "contacts.json"}',
        f'controller:={"alpamayo" if args.alpamayo else "nav2"}',
    ]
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
    if args.robot == 'g1':
        launch_command.append(f'g1_root:={g1_root}')
    if args.fidelity_config:
        launch_command.append(f'fidelity_config:={args.fidelity_config}')
    launch_command.append(f'localization_map:={args.localization_map}')
    with ExitStack() as stack:
        log = stack.enter_context(log_path.open('w', encoding='utf-8'))
        stack.callback(save_video, trace, avatar_root, args.browser)
        services = start_browser_viewer(stack, log, interactive=args.game_controls) if args.browser else []
        if args.game_controls:
            return run_game(stack, args, case, load_site(case.map), trace, avatar_root, g1_root)
        console_command = Path(get_package_prefix('rcpt_bringup')) / 'lib/rcpt_bringup/demo_cli'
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
            if launch.poll() is not None or any(process.poll() is not None for process in services):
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
    parser.add_argument('--browser', action='store_true')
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
