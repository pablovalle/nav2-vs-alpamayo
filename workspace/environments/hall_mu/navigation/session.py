"""Run the existing text console or staged action tests against the hall launch."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['view', 'headless', 'validate'])
    parser.add_argument('--robot', choices=('g1', 'go2'), default='go2')
    parser.add_argument('--fidelity', choices=('legacy', 'low', 'high'), default='legacy')
    parser.add_argument('--initial-pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'),
                        help='Independent operator prior for global localization; defaults to the start pose')
    parser.add_argument('--fidelity-config', default='')
    parser.add_argument('--localization-map', default='auto')
    parser.add_argument('--sensor-seed', type=int, default=0)
    parser.add_argument('--alpamayo', action='store_true')
    parser.add_argument('--safety-shield', action='store_true')
    parser.add_argument('--g1-root', default=os.environ.get('HALL_NAV_G1_ROOT', ''))
    parser.add_argument('--level', choices=['coordinates', 'semantic', 'language', 'all'], default='all')
    parser.add_argument('--destination', default='all')
    parser.add_argument('--start-pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    parser.add_argument('--blocked-goal', choices=['sofa_side', 'wc_sign_side'], default='')
    parser.add_argument('--record', action='store_true', help='Save actual MuJoCo states at 50 simulation FPS for offline rendering')
    parser.add_argument('--reply', action='append', default=[], help='Clarification answer for an automated language case; repeat for several turns')
    parser.add_argument('--lang', choices=['es', 'en', 'eu'], default='es')
    parser.add_argument('--text', default='')
    args = parser.parse_args()

    work = Path(os.environ['HALL_NAV_RUN'])
    log = (work / 'launch.log').open('w')
    backend = ('rko_slam' if args.robot == 'g1' else 'point_lio_amcl') if args.fidelity == 'high' else None
    (work / 'localization.json').write_text(json.dumps(dict(
        fidelity=args.fidelity,
        robot=args.robot,
        backend=backend,
        fidelity_config=args.fidelity_config,
        imu_fused=args.fidelity == 'high',
        initial_prior=args.initial_pose,
        sensor_seed=args.sensor_seed,
        truth_topic='/simulation/true_odom',
        truth_use='evaluation only in high fidelity',
    ), indent=2) + '\n')

    command = [
        'ros2', 'launch', str(HERE / 'hall.launch.py'),
        f'viewer:={str(args.action == "view").lower()}',
        f'robot:={args.robot}',
        f'fidelity:={args.fidelity}',
        f'sensor_seed:={args.sensor_seed}',
        f'localization_map:={args.localization_map}',
    ]
    if args.fidelity_config:
        command.append(f'fidelity_config:={args.fidelity_config}')
    print(f'Fidelity: {args.fidelity} (robot={args.robot}, backend={backend or "ground_truth/legacy"})', flush=True)
    if args.alpamayo:
        command.append('controller:=alpamayo')
        command.append(f'safety_shield:={str(args.safety_shield).lower()}')
        if os.environ.get('RCPT_ALPAMAYO_MODEL'):
            command.append(f'alpamayo_model:={os.environ["RCPT_ALPAMAYO_MODEL"]}')
        if os.environ.get('RCPT_ALPAMAYO_URL'):
            command.append(f'alpamayo_url:={os.environ["RCPT_ALPAMAYO_URL"]}')
        if os.environ.get('RCPT_ALPAMAYO_DEVICE'):
            command.append(f'alpamayo_device:={os.environ["RCPT_ALPAMAYO_DEVICE"]}')
        if os.environ.get('RCPT_ALPAMAYO_DTYPE'):
            command.append(f'alpamayo_dtype:={os.environ["RCPT_ALPAMAYO_DTYPE"]}')
    if args.g1_root:
        command.append(f'g1_root:={args.g1_root}')
    if args.record:
        command.append('trace_dir:=' + str(work / 'trace'))
    if args.blocked_goal:
        command.append(f'blocked_goal:={args.blocked_goal}')
    if args.start_pose:
        x, y, yaw = args.start_pose
        command.append('start_pose:=' + json.dumps([x, y, math.radians(yaw)]))
    if args.initial_pose:
        x, y, yaw = args.initial_pose
        command.append('localization_initial_pose:=' + json.dumps([x, y, math.radians(yaw)]))

    launch = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        from validate import Observer
        import rclpy
        rclpy.init()
        observer = Observer()
        observer.language = args.lang
        observer.wait_ready(launch, require_nav2=not args.alpamayo)
        if args.record and not observer.wait(lambda: all(
            any(s.node_name == 'hall_conversation_capture' for s in observer.get_subscriptions_info_by_topic(topic))
            for topic in ('/asr/transcript', '/dialogue/say')), 15):
            raise RuntimeError('Conversation recorder is not ready; inspect launch.log')
        if args.action == 'validate':
            result = observer.validate(args.level, args.destination, work, args.text, args.reply)
            code = 0 if result else 1
        else:
            observer.destroy_node()
            rclpy.shutdown()
            observer = None
            code = subprocess.call(['ros2', 'run', 'rcpt_bringup', 'demo_cli', '--lang', args.lang, '--ros-args', '-p', 'use_sim_time:=true'])
        return code
    finally:
        if 'observer' in locals() and observer is not None:
            observer.destroy_node()
            rclpy.try_shutdown()
        if launch.poll() is None:
            os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGTERM)
            launch.wait(timeout=10)
        log.close()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
