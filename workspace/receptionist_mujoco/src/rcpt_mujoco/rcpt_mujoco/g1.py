"""Run the velocity-conditioned G1 policy from Unitree RL Gym's MuJoCo example."""

import math
from pathlib import Path

import mujoco
import numpy as np
import yaml

from .world import MujocoWorld, Pose, Velocity

MODEL = Path('resources/robots/g1_description/g1_12dof.xml')
CONFIG = Path('deploy/deploy_mujoco/configs/g1.yaml')


class G1World(MujocoWorld):
    def __init__(self, scene: Path, start: Pose, obstacle_xy: tuple[float, float] | None, root: Path, *, pedestrians=()):
        import torch

        super().__init__(scene, obstacle_xy, pedestrians=pedestrians)
        config = yaml.safe_load((root / CONFIG).read_text())
        if (self.model.nq, self.model.nv, self.model.nu) != (19, 18, 12) or config['num_obs'] != 47:
            raise ValueError('expected Unitree RL Gym’s floating-base, 12-actuator G1 model and 47-input policy')
        self._substep = float(config['simulation_dt'])
        self._substeps_per_tick = round(self.dt / self._substep)
        if not math.isclose(self._substeps_per_tick * self._substep, self.dt):
            raise ValueError('the policy simulation step must divide the 10 ms ROS stepping interval')
        self.model.opt.timestep = self._substep
        self._decimation = int(config['control_decimation'])
        self._physics_steps = 0

        self._home = np.asarray(config['default_angles'])
        self._kp = np.asarray(config['kps'])
        self._kd = np.asarray(config['kds'])
        self._cmd_scale = np.asarray(config['cmd_scale'])
        self._pos_scale = config['dof_pos_scale']
        self._vel_scale = config['dof_vel_scale']
        self._omega_scale = config['ang_vel_scale']
        self._action_scale = config['action_scale']
        self._rotation = np.empty(9)
        self._action = np.zeros(self.model.nu, dtype=np.float32)
        self._joint_targets = self._home.copy()
        self._torch = torch
        torch.set_num_threads(1)
        weights = config['policy_path'].replace('{LEGGED_GYM_ROOT_DIR}', str(root))
        self._policy = torch.jit.load(weights, map_location='cpu').eval()

        self._place(start)

    def reset(self, start: Pose) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self._physics_steps = self.steps = 0
        self._action.fill(0.)
        self._joint_targets[:] = self._home
        self.velocity = (0., 0., 0.)
        self._place(start)

    def _place(self, start: Pose) -> None:
        x, y, yaw = start
        self.data.qpos[:2] = (x, y)
        self.data.qpos[3:7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        self.data.qpos[7:] = self._home
        mujoco.mj_forward(self.model, self.data)
        if self._environment_contact():
            raise ValueError('the G1 start pose intersects the environment')

    @property
    def pose(self) -> Pose:
        x, y = self.data.qpos[:2]
        w, qx, qy, qz = self.data.qpos[3:7]
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return float(x), float(y), yaw

    def _update_policy(self, velocity: Velocity) -> None:
        # Ordering and 0.8 s gait phase follow the policy's observation contract.
        mujoco.mju_quat2Mat(self._rotation, self.data.qpos[3:7])
        phase = math.tau * (self._physics_steps * self._substep % 0.8) / 0.8
        features = np.concatenate([
            self.data.qvel[3:6] * self._omega_scale,
            -self._rotation[6:],  # world gravity projected into the floating base
            self._cmd_scale * velocity,
            (self.data.qpos[7:] - self._home) * self._pos_scale,
            self.data.qvel[6:] * self._vel_scale,
            self._action,
            [math.sin(phase), math.cos(phase)],
        ]).astype(np.float32)
        with self._torch.inference_mode():
            self._action = self._policy(self._torch.from_numpy(features[None, :])).numpy().reshape(-1)
        self._joint_targets = self._home + self._action * self._action_scale

    def step(self, velocity: Velocity) -> None:
        old_yaw = self.pose[2]
        self._advance_pedestrians((self.steps + 1) * self.dt)
        contacts = {}
        for _ in range(self._substeps_per_tick):
            if self._physics_steps % self._decimation == 0:
                self._update_policy(velocity)
            self.data.ctrl[:] = self._kp * (self._joint_targets - self.data.qpos[7:]) - self._kd * self.data.qvel[6:]
            mujoco.mj_step(self.model, self.data)
            for geom in self._environment_contacts():
                contacts.setdefault(geom, self.data.time)
            self._physics_steps += 1
            self.capture_study_clearance()
        self.steps += 1
        self._record_contact_step(contacts)
        if self.data.qpos[2] < 0.4:
            raise RuntimeError('the simulated G1 fell')

        vx, vy = self.data.qvel[:2]
        yaw = self.pose[2]
        c, s = math.cos(yaw), math.sin(yaw)
        self.velocity = (float(c * vx + s * vy), float(-s * vx + c * vy), math.remainder(yaw - old_yaw, math.tau) / self.dt)
