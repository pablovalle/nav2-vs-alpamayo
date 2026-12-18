"""Unitree walking policy and ROS-facing state for the separate PhysX worker."""
import base64
from contextlib import suppress
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
from time import monotonic

import numpy as np
import torch
import yaml

from .pedestrians import PedestrianMotion

ROOT = Path(__file__).resolve().parents[1]
FPS = 20
BEAMS = 720
ANGLE_STEP = math.tau / BEAMS
ANGLE_MIN = -math.pi
FRONT_BEAMS = round(math.radians(40) / ANGLE_STEP)
FRONT_INDICES = slice(BEAMS // 2 - FRONT_BEAMS, BEAMS // 2 + FRONT_BEAMS + 1)
RANGE_MIN = .05
RANGE_MAX = 15.
LASER_HEIGHT = .65


class IsaacWorld:
    dt = .01

    def __init__(self, start, obstacle_xy, pedestrians, objects, *, study=False, clearance_ids=(),
                 video_file='', robot='g1', game_controls=False, output=None, hall=False, rgb_camera=False):
        if robot not in ('g1', 'go2'):
            raise ValueError(f'Unsupported Isaac Sim robot: {robot}')
        self.robot = robot
        self.game_controls = game_controls
        self.keyboard_velocity = (0., 0., 0.)
        self.next_game_frame = 0
        go2 = robot == 'go2'
        torch.set_num_threads(1)
        if go2:
            from .go2 import assets, config, load_walk_policy
            robot_assets = assets()
            self.policy = config()
            self.stiffness = np.full(12, self.policy['stiffness'])
            self.damping = self.policy['damping_scale'] * np.sqrt(self.stiffness)
            self.model = load_walk_policy()
        else:
            self.policy = yaml.safe_load((ROOT / 'policy/g1.yaml').read_text())
            self.model = torch.jit.load(str(ROOT / 'policy/motion.pt'), map_location='cpu').eval()
        self.laser_height = self.policy.get('laser_height_m', LASER_HEIGHT)
        self.fall_height = self.policy.get('fall_height_m', .4)
        self.home = np.asarray(self.policy['default_angles'])
        self.substep = float(self.policy['simulation_dt'])
        self.substeps = round(self.dt / self.substep)
        self.decimation = self.policy['control_decimation']
        if not math.isclose(self.dt, self.substeps*self.substep) or self.decimation % self.substeps:
            raise ValueError('The policy interval and physics substeps must align with ROS ticks')
        self.frame_steps = round(1 / (self.dt * FPS))
        self.steps = self.contact_steps = 0
        self.contacts = {}
        self.study_contacts = []
        self.study_clearance_steps = []
        self.velocity = (0., 0., 0.)
        self.pose = tuple(start)
        self.obstacle_xy = obstacle_xy
        self.obstacle_z = -5.
        yaw = start[2]
        self.qpos = np.array([*start[:2], self.policy.get('initial_height_m', .793), math.cos(yaw/2), 0., 0., math.sin(yaw/2), *self.home])
        self.qvel = np.zeros(18)
        self.previous_action = np.zeros(16 if go2 else 12, dtype=np.float32)
        self.targets = self.home.copy()
        self.pedestrians = [PedestrianMotion(person) for person in pedestrians]
        self._angles = ANGLE_MIN + np.arange(BEAMS)*ANGLE_STEP
        ffmpeg = shutil.which('ffmpeg') if video_file else os.environ.get('RCPT_ISAAC_FFMPEG')
        if video_file and not ffmpeg:
            raise RuntimeError('FFmpeg is required for the study video')
        self.recording_video = bool(ffmpeg)
        headless = os.environ.get('RCPT_ISAAC_HEADLESS') == '1'
        capture = os.environ.get('RCPT_ISAAC_CAPTURE') == '1'
        self.rgb_camera = bool(rgb_camera)
        self.latest_rgb = None
        self.render = not headless or capture or self.recording_video or self.rgb_camera

        runner = Path(os.environ['RCPT_ISAAC_PYTHON'])
        # The two conda environments have different Python versions and native dependencies.
        # Strip ROS / outer-conda library paths while preserving system or NVIDIA driver compat paths.
        env = os.environ.copy()
        strip_prefixes = tuple(
            os.path.realpath(path)
            for key in ('CONDA_PREFIX', 'VIRTUAL_ENV', 'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH')
            for path in env.get(key, '').split(os.pathsep)
            if path
        )
        raw_ld = env.get('LD_LIBRARY_PATH', '')
        for key in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH', 'CONDA_PREFIX', 'VIRTUAL_ENV',
                    'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'QT_PLUGIN_PATH', 'QT_QPA_PLATFORM_PLUGIN_PATH'):
            env.pop(key, None)
        if raw_ld:
            kept_ld = [
                entry for entry in raw_ld.split(os.pathsep)
                if entry and not any(
                    os.path.realpath(entry) == prefix or os.path.realpath(entry).startswith(prefix + os.sep)
                    for prefix in strip_prefixes
                )
            ]
            if kept_ld:
                env['LD_LIBRARY_PATH'] = os.pathsep.join(kept_ld)
        # A worker venv may reuse a Conda interpreter. Keep its own native
        # libraries (GLU/Vulkan), never the ROS process's LD_LIBRARY_PATH.
        base_prefix=Path(subprocess.check_output([str(runner),'-c','import sys; print(sys.base_prefix)'],
            env=env,text=True,timeout=15).strip())
        env.update(CONDA_PREFIX=str(runner.parent.parent), PATH=str(runner.parent) + ':/usr/local/bin:/usr/bin:/bin',
                   LD_LIBRARY_PATH=os.pathsep.join(dict.fromkeys([str(runner.parent.parent / 'lib'),str(base_prefix/'lib')]+env.get('LD_LIBRARY_PATH','').split(os.pathsep))),
                   PYTHONNOUSERSITE='1')
        out = Path(output or os.environ.get('RCPT_STAGE_DIR', os.getcwd())).resolve()
        out.mkdir(parents=True, exist_ok=True)
        self.peer, child = socket.socketpair()
        self.reader = self.peer.makefile('rb')
        with child, (out / 'isaac.log').open('w') as log:
            self.process = subprocess.Popen([str(runner), str(ROOT / 'engine.py'), str(child.fileno())],
                                            env=env, pass_fds=(child.fileno(),), stdout=log,
                                            stderr=subprocess.STDOUT, start_new_session=True)
        print(f'Isaac Sim log: {out / "isaac.log"}', flush=True)
        try:
            self.peer.settimeout(840)
            renderer = os.environ.get('RCPT_ISAAC_RENDERER', 'RaytracedLighting')
            light = os.environ.get('RCPT_ISAAC_LIGHT') == '1' and renderer != 'PathTracing'
            if renderer == 'PathTracing':
                resolution = (3840, 2160)
            else:
                resolution = (960, 540) if light else (1920, 1080)
            if video_file and os.environ.get('RCPT_ISAAC_VIDEO_RESOLUTION'):
                resolution=tuple(int(v) for v in os.environ['RCPT_ISAAC_VIDEO_RESOLUTION'].lower().split('x'))
                if len(resolution)!=2 or any(v<128 or v%2 for v in resolution):
                    raise ValueError('Observer video resolution requires two even dimensions >=128')
            answer = self.exchange(dict(
                scene=str(ROOT / ('hall_mu/hall.usdc' if hall else 'scene/reception.usdc')),
                start=list(start), out=str(out), robot=robot, hall=hall,
                robot_usd=str(robot_assets / 'go2.usd') if go2 else '',
                initial_height=float(self.qpos[2]), motor_speed_limit=self.policy.get('motor_speed_limit'),
                home=self.home.tolist(), joints=self.policy['joints'],
                kp=self.stiffness.tolist() if go2 else self.policy['kps'],
                kd=self.damping.tolist() if go2 else self.policy['kds'], limits=self.policy['effort_limits'], dt=self.substep, substeps=self.substeps,
                avatar_root=str(ROOT / 'assets/avatars'), people={
                    person.id: {'pose': motion.pose, 'avatar': person.avatar}
                    for person, motion in zip(pedestrians, self.pedestrians)
                }, objects=objects, study=study, clearance_ids=clearance_ids,
                renderer=renderer,
                headless=headless, light=light, resolution=resolution,
                ffmpeg=ffmpeg, video_fps=FPS, video_file=video_file, capture=capture,
                game_controls=game_controls, rgb_camera=self.rgb_camera))
            if not answer.get('ready'):
                raise RuntimeError(f'Unexpected response from Isaac Sim: {answer}')
            # The first physical/render frame can compile RTX pipelines after
            # Kit reports ready. This is still pre-navigation initialization.
            # Keep the normal watchdog after the initial two simulation seconds.
            self.peer.settimeout(300)
        except BaseException:
            self.close()
            raise

    @property
    def time(self):
        return self.steps * self.dt

    @property
    def pedestrians_completed(self):
        return sum(person.completed for person in self.pedestrians)

    def exchange(self, message):
        self.peer.sendall(json.dumps(message, allow_nan=False).encode() + b'\n')
        line = self.reader.readline()
        if not line:
            raise RuntimeError('Isaac Sim exited. See isaac.log in the run directory.')
        response = json.loads(line)
        if 'error' in response:
            raise RuntimeError(response['error'])
        return response

    def update_policy(self, velocity):
        qw, qx, qy, qz = self.qpos[3:7]
        gravity = (2*(qw*qy - qx*qz), -2*(qw*qx + qy*qz), 2*(qx*qx + qy*qy) - 1)
        cfg = self.policy
        if self.robot == 'go2':
            features = np.concatenate((
                self.qvel[3:6]*cfg['angular_velocity_scale'], gravity,
                np.asarray(velocity)*cfg['command_scale'], self.qpos[7:] - self.home,
                self.qvel[6:]*cfg['joint_velocity_scale'], self.previous_action,
            )).astype(np.float32)
            with torch.inference_mode():
                action = self.model(torch.from_numpy(features[None, :])).numpy().reshape(16)
            if not np.isfinite(action).all():
                raise RuntimeError('Go2 Walk produced a non-finite action')
            self.previous_action[:] = np.clip(action, -100., 100.)
            desired = self.home + cfg['action_scale']*self.previous_action[:12]
            limit = cfg['target_step_limit']
            self.targets += np.clip(desired - self.targets, -limit, limit)
            self.stiffness[:] = np.repeat(np.clip(
                cfg['stiffness'] + cfg['stiffness_scale']*self.previous_action[12:], *cfg['stiffness_range']), 3)
            self.damping[:] = cfg['damping_scale'] * np.sqrt(self.stiffness)
            return
        phase = math.tau * (self.time % .8) / .8
        features = np.concatenate((
            self.qvel[3:6]*cfg['ang_vel_scale'], gravity, np.asarray(velocity)*cfg['cmd_scale'],
            (self.qpos[7:] - self.home)*cfg['dof_pos_scale'], self.qvel[6:]*cfg['dof_vel_scale'],
            self.previous_action, (math.sin(phase), math.cos(phase)),
        )).astype(np.float32)
        with torch.inference_mode():
            self.previous_action = self.model(torch.from_numpy(features[None, :])).numpy().reshape(-1)
        self.targets = self.home + self.previous_action*cfg['action_scale']

    def step(self, velocity):
        if self.game_controls:
            velocity = self.keyboard_velocity
        for person in self.pedestrians:
            person.advance(self.time + self.dt, self.pose[:2])
        if self.steps*self.substeps % self.decimation == 0:
            self.update_policy(velocity)
        actors = {p.id: (*p.pose[:2], 0., p.pose[2]) for p in self.pedestrians}
        actors['service_obstacle'] = (*self.obstacle_xy, self.obstacle_z, 0.)
        frame_due = (self.steps >= self.next_game_frame if self.game_controls
                     else self.steps % self.frame_steps == 0)
        command = dict(
            target=self.targets.tolist(),
            actors=actors,
            render=self.render and frame_due,
            capture_rgb=self.rgb_camera and (self.steps % 20 == 0),
        )
        if self.robot == 'go2':
            command.update(kp=self.stiffness.tolist(), kd=self.damping.tolist())
        frame_started = monotonic() if self.game_controls and command['render'] else None
        state = self.exchange(command)
        # Report completed calls from the native physics worker, rather than
        # deriving a nominal count from ROS adapter ticks.
        self._physics_steps = int(state['native_physics_steps'])
        if self.game_controls:
            if state.get('closed'):
                return False
            self.keyboard_velocity = state['keyboard_velocity']
            if frame_started is not None:
                # Run more fixed physics ticks between renders when RTX takes longer.
                frame_seconds = min(monotonic() - frame_started, .25)
                self.next_game_frame = self.steps + max(self.frame_steps, round(frame_seconds / self.dt))
        old_yaw = self.pose[2]
        self.qpos[:] = state['qpos']
        self.qvel[:] = state['qvel']
        self.steps += 1
        if self.steps == round(2. / self.dt):
            self.peer.settimeout(60)
        if not np.isfinite(self.qpos).all() or self.qpos[2] < self.fall_height:
            raise RuntimeError(f'{self.robot.upper()} lost its stance at {self.time:.2f} simulation seconds '
                               f'(base height {self.qpos[2]:.3f} m)')
        x, y, _, qw, qx, qy, qz = self.qpos[:7]
        yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
        self.pose = (float(x), float(y), yaw)
        vx, vy = self.qvel[:2]
        c, s = math.cos(yaw), math.sin(yaw)
        self.velocity = (float(c*vx+s*vy), float(-s*vx+c*vy), math.remainder(yaw-old_yaw, math.tau)/self.dt)
        self.study_contacts = state['study_contacts']
        self.study_clearance_steps = state['study_clearance_steps']
        if 'rgb' in state:
            rgb_info = state['rgb']
            self.latest_rgb = (int(rgb_info['w']), int(rgb_info['h']), base64.b64decode(rgb_info['data']))
        else:
            self.latest_rgb = None
        if state['contacts']:
            self.contact_steps += 1
            for kind, identifier in {tuple(contact) for contact in state['contacts']}:
                record = self.contacts.setdefault((kind, identifier), {
                    'type': kind, 'id': identifier, 'first_contact_sim_s': round(self.time, 6), 'contact_steps': 0
                })
                record['contact_steps'] += 1

    def simulation_report(self):
        contacts = sorted(self.contacts.values(), key=lambda contact: contact['first_contact_sim_s'])
        first = contacts[0] if contacts else {}
        return {
            'contact_steps': self.contact_steps, 'first_contact_sim_s': first.get('first_contact_sim_s'),
            'first_contact_entity': first.get('id'), 'first_contact_type': first.get('type'),
            'contacts_by_entity': contacts, 'completed_pedestrian_ids': [p.id for p in self.pedestrians if p.completed],
        }

    def set_obstacle(self, enabled):
        if enabled and math.dist(self.pose[:2], self.obstacle_xy) < .62:
            raise ValueError('The obstacle would overlap the robot')
        self.obstacle_z = 0. if enabled else -5.

    def raycast(self, origin, directions, max_range, *, full_sensors=False):
        encoded = base64.b64encode(np.asarray(directions, dtype='<f4').tobytes()).decode('ascii')
        result = self.exchange(dict(rays=encoded, origin=origin.tolist(), limit=max_range, full_sensors=full_sensors))
        if full_sensors:self.sensor_occlusion=result.get('sensor_occlusion')
        return np.frombuffer(base64.b64decode(result['distances']), dtype='<f4')

    def scan(self):
        x, y, yaw = self.pose
        angles = self._angles + yaw
        directions = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(BEAMS)))
        distances = self.raycast(np.array([x, y, self.laser_height]), directions, RANGE_MAX)
        return np.where((distances >= RANGE_MIN) & (distances <= RANGE_MAX), distances, np.inf)

    def close(self):
        with suppress(OSError):
            # Let the worker complete any pending reply before it receives EOF.
            self.peer.shutdown(socket.SHUT_WR)
        grace = 20 if self.recording_video else 8
        try:
            for stop, timeout in ((lambda: None, grace), (self.process.terminate, 3), (self.process.kill, None)):
                stop()
                try:
                    self.process.wait(timeout=timeout)
                    return
                except subprocess.TimeoutExpired:
                    continue
        finally:
            self.reader.close()
            self.peer.close()

