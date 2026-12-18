"""Articulated Go2 world with the bundled Walk controller and L1."""

import math

import mujoco
import numpy as np

from .footprint import rectangle_clearance
from .go2_control import POLICY, Go2Controller, load_config
from .l1_lidar import L1Lidar
from .world import MujocoWorld


class Go2World(MujocoWorld):
    scan_frame = 'base_footprint'

    def __init__(self, scene, start, obstacle_xy, share, *, pedestrians=(), seed=0):
        super().__init__(scene, obstacle_xy, pedestrians=pedestrians)
        self.config = load_config(share)
        self.footprint = self.config['footprint']
        self.robot_radius_m = max(math.hypot(*point) for point in self.footprint)
        self.controller = Go2Controller(self.model, self.data, share / POLICY, self.config)
        self._substeps = round(self.dt / self.model.opt.timestep)
        if not math.isclose(self._substeps * self.model.opt.timestep, self.dt):
            raise ValueError('Go2 physics step must divide the ROS stepping interval')
        self._floor_id = int(self.model.geom('floor').id)
        self._feet = {int(self.model.geom(name).id) for name in ('FR', 'FL', 'RR', 'RL')}
        self._chassis = {geom for geom in self._robot_geoms
                         if self.model.geom_bodyid[geom] == self.controller.base_id}
        self.controller.reset(start)
        if self._environment_contact():
            raise ValueError('the Go2 start pose intersects the environment')
        self._ray_groups[0] = 1
        self.lidar = L1Lidar(self, self.config['lidar'], seed)
        self.range_min = self.config['lidar']['range_min_m']
        self.range_max = self.config['lidar']['range_max_m']

    @property
    def pose(self):
        x, y = self.data.qpos[:2]
        w, qx, qy, qz = self.data.qpos[3:7]
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return float(x), float(y), yaw

    @property
    def base_in_footprint(self):
        yaw = self.pose[2]
        rotation = np.empty(4)
        mujoco.mju_mulQuat(rotation, np.array([math.cos(yaw / 2), 0.0, 0.0, -math.sin(yaw / 2)]),
                           self.data.qpos[3:7])
        return float(self.data.qpos[2]), rotation

    def _environment_contacts(self):
        yield from super()._environment_contacts()
        for contact in self.data.contact:
            if contact.dist < 0:
                a, b = contact.geom1, contact.geom2
                if a == self._floor_id and b in self._robot_geoms - self._feet:
                    yield a
                elif b == self._floor_id and a in self._robot_geoms - self._feet:
                    yield b

    @property
    def fallen(self):
        if not np.isfinite(self.data.qpos).all():
            return True
        if self.data.xmat[self.controller.base_id].reshape(3, 3)[2, 2] <= 0:
            return True
        return any(contact.dist < 0 and (
            contact.geom1 == self._floor_id and contact.geom2 in self._chassis
            or contact.geom2 == self._floor_id and contact.geom1 in self._chassis)
            for contact in self.data.contact)

    def clearance_to_point(self, point):
        return rectangle_clearance(self.pose, point, self.footprint)

    def contact_motion_speed(self):
        vx, vy, wz = self.velocity
        return max(math.hypot(vx - wz * y, vy + wz * x) for x, y in self.footprint)

    def scan(self):
        return self.lidar.scan()

    def simulation_report(self):
        from .go2_control import POLICY_SHA256
        return {**super().simulation_report(), 'robot': 'go2', 'policy_sha256': POLICY_SHA256,
                'physics_dt': float(self.model.opt.timestep), 'policy_dt': self.config['policy_dt'],
                'footprint': self.footprint, 'lidar': self.config['lidar'], 'fallen': self.fallen}

    def step(self, velocity, *, manual=False):
        old_yaw = self.pose[2]
        limits = self.config['limits']
        if not manual:
            velocity = np.clip(velocity, [limits['min_vx'], -limits['max_vy'], -limits['max_wz']],
                               [limits['max_vx'], limits['max_vy'], limits['max_wz']])
        self._advance_pedestrians((self.steps + 1) * self.dt)
        contacts = {}
        for _ in range(self._substeps):
            self.controller.control(velocity)
            mujoco.mj_step(self.model, self.data)
            for geom in self._environment_contacts():
                contacts.setdefault(geom, self.data.time)
            self.capture_study_clearance()
        self.steps += 1
        mujoco.mj_forward(self.model, self.data)
        yaw = self.pose[2]
        vx, vy = self.data.qvel[:2]
        c, s = math.cos(yaw), math.sin(yaw)
        self.velocity = (float(c * vx + s * vy), float(-s * vx + c * vy),
                         math.remainder(yaw - old_yaw, math.tau) / self.dt)
        self._record_contact_step(contacts)
        if self.fallen:
            raise RuntimeError('the simulated Go2 fell')
