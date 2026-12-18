"""CPU Walk policy and joint control for the articulated Go2."""

import hashlib
import math
from pathlib import Path

import mujoco
import numpy as np
import yaml

MODEL = Path('scenes/go2/go2.xml')
CONFIG = Path('config/go2.yaml')
POLICY = Path('policies/go2/walk.pt')
POLICY_SHA256 = '65367faebe875faddd8513e12fc3211b9185857e59b3e5cabbef454d46976dfc'


def load_config(share):
    return yaml.safe_load((Path(share) / CONFIG).read_text())


class Go2Controller:
    def __init__(self, model, data, policy, config):
        import torch

        if (model.nq, model.nv, model.nu) != (19, 18, 12):
            raise ValueError('expected a floating-base, twelve-actuator Go2')
        policy = Path(policy)
        if hashlib.sha256(policy.read_bytes()).hexdigest() != POLICY_SHA256:
            raise ValueError('Go2 Walk checkpoint hash mismatch')
        self.model, self.data, self.config = model, data, config
        self.base_id = int(model.body('base_link').id)
        sensor = model.sensor('imu_gyro')
        if int(sensor.dim[0]) != 3:
            raise ValueError('expected the Go2 three-axis IMU gyro')
        address = int(sensor.adr[0])
        self.gyro = slice(address, address + 3)
        joints = [model.joint(name) for name in config['joint_names']]
        self.qpos_ids = np.array([int(joint.qposadr[0]) for joint in joints])
        self.qvel_ids = np.array([int(joint.dofadr[0]) for joint in joints])
        self.ctrl_ids = np.array([int(model.actuator(name.removesuffix('_joint')).id)
                                  for name in config['joint_names']])
        self.home = np.asarray(config['default_angles'])
        ratio = config['policy_dt'] / config['physics_dt']
        self.decimation = round(ratio)
        if self.decimation < 1 or not math.isclose(ratio, self.decimation):
            raise ValueError('Go2 policy interval must divide into physics steps')
        model.opt.timestep = config['physics_dt']
        torch.set_num_threads(1)
        state = torch.load(policy, map_location='cpu', weights_only=True)['model_state_dict']
        self.actor = torch.nn.Sequential(
            torch.nn.Linear(49, 512), torch.nn.ELU(),
            torch.nn.Linear(512, 256), torch.nn.ELU(),
            torch.nn.Linear(256, 128), torch.nn.ELU(),
            torch.nn.Linear(128, 16),
        )
        self.actor.load_state_dict({name.removeprefix('actor.'): value for name, value in state.items()
                                   if name.startswith('actor.')}, strict=True)
        self.actor.eval()
        self._torch = torch
        self.action = np.zeros(16, dtype=np.float32)
        self.target = self.home.copy()
        self.stiffness = np.full(12, config['stiffness'])
        self.damping = config['damping_scale'] * np.sqrt(self.stiffness)
        self.steps = 0

    def reset(self, start=(0.0, 0.0, 0.0)):
        mujoco.mj_resetData(self.model, self.data)
        x, y, yaw = start
        self.data.qpos[:3] = (x, y, self.config['initial_height_m'])
        self.data.qpos[3:7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        self.data.qpos[self.qpos_ids] = self.home
        self.action[:] = 0.0
        self.target[:] = self.home
        self.stiffness[:] = self.config['stiffness']
        self.damping[:] = self.config['damping_scale'] * np.sqrt(self.stiffness)
        self.steps = 0
        mujoco.mj_forward(self.model, self.data)

    def observation(self, velocity):
        config = self.config
        rotation = self.data.xmat[self.base_id].reshape(3, 3)
        return np.concatenate((
            self.data.sensordata[self.gyro] * config['angular_velocity_scale'],
            rotation.T @ [0.0, 0.0, -1.0],
            np.asarray(velocity) * config['command_scale'],
            self.data.qpos[self.qpos_ids] - self.home,
            self.data.qvel[self.qvel_ids] * config['joint_velocity_scale'],
            self.action,
        )).astype(np.float32)

    def control(self, velocity):
        config = self.config
        if self.steps % self.decimation == 0:
            observation = self.observation(velocity)
            if observation.shape != (49,) or not np.isfinite(observation).all():
                raise RuntimeError('invalid Go2 Walk observation')
            with self._torch.inference_mode():
                action = self.actor(self._torch.from_numpy(observation[None, :])).numpy().reshape(16)
            if not np.isfinite(action).all():
                raise RuntimeError('Go2 Walk produced a non-finite action')
            self.action[:] = np.clip(action, -100.0, 100.0)
            desired = self.home + config['action_scale'] * self.action[:12]
            limit = config['target_step_limit']
            self.target += np.clip(desired - self.target, -limit, limit)
            self.stiffness[:] = np.repeat(np.clip(
                config['stiffness'] + config['stiffness_scale'] * self.action[12:],
                *config['stiffness_range']), 3)
            self.damping[:] = config['damping_scale'] * np.sqrt(self.stiffness)
        torque = self.stiffness * (self.target - self.data.qpos[self.qpos_ids])
        torque -= self.damping * self.data.qvel[self.qvel_ids]
        ranges = self.model.actuator_ctrlrange[self.ctrl_ids]
        self.data.ctrl[self.ctrl_ids] = np.clip(torque, ranges[:, 0], ranges[:, 1])
        self.steps += 1


class Go2Driver:
    def __init__(self, client, limits):
        self.client, self.limits = client, limits
        self._command = (0.0, 0.0, 0.0)
        self._stamp = None
        self._odom_stamp = None
        self._halt = False
        self.block_reason = None

    def on_cmd_vel(self, vx, vy, wz, now):
        limits = self.limits
        self._command = tuple(np.clip((vx, vy, wz),
                                     (limits['min_vx'], -limits['max_vy'], -limits['max_wz']),
                                     (limits['max_vx'], limits['max_vy'], limits['max_wz'])))
        self._stamp = now

    def on_odom(self, yaw, now):
        self._odom_stamp = now

    def set_halt(self, halted):
        self._halt = halted

    def tick(self, now):
        stale = self._stamp is None or now - self._stamp >= self.limits['cmd_timeout_s']
        odom_stale = self._odom_stamp is None or now - self._odom_stamp >= self.limits['cmd_timeout_s']
        self.block_reason = ('localisation lost' if self._halt else 'command stale' if stale
                             else 'odometry stale' if odom_stale else None)
        if self.block_reason:
            self.client.StopMove()
        else:
            self.client.Move(*self._command)

    def shutdown(self):
        self.client.StopMove()
