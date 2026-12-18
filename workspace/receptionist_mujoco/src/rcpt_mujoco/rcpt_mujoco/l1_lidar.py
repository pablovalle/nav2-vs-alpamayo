"""Geometric hemisphere sampling at the factory Go2 L1 mount."""

import math

import numpy as np

from .world import ANGLE_MIN, ANGLE_STEP, BEAMS


class L1Lidar:
    def __init__(self, world, config, seed=0):
        self.world, self.p = world, config
        self.site_id = int(world.model.site('go2_lidar').id)
        self.rng = np.random.default_rng(seed)
        self.layers = round(config['points_per_second'] * config['scan_period_s'] / BEAMS)
        self.azimuths = ANGLE_MIN + np.arange(BEAMS) * ANGLE_STEP
        self._azimuth = np.tile(self.azimuths, self.layers)
        self._stratum = np.repeat(np.arange(self.layers), BEAMS)
        self._hit_ids = np.empty(len(self._azimuth), dtype=np.int32)
        self._distances = np.empty(len(self._azimuth))
        self._directions = np.empty((len(self._azimuth), 3))

    def scan(self):
        world, config = self.world, self.p
        z = (self._stratum + self.rng.random(len(self._azimuth))) / self.layers
        radial = np.sqrt(1 - z * z)
        azimuth = self._azimuth + self.rng.uniform(-ANGLE_STEP / 2, ANGLE_STEP / 2, len(z))
        self._directions[:] = np.column_stack((radial * np.cos(azimuth), radial * np.sin(azimuth), z))
        rotation = world.data.site_xmat[self.site_id].reshape(3, 3)
        directions = self._directions @ rotation.T
        origin = world.data.site_xpos[self.site_id]
        world.raycast(origin, directions, self._hit_ids, self._distances, config['range_max_m'])
        hits = origin + self._distances[:, None] * directions
        valid = ((self._distances >= config['range_min_m'])
                 & (self._distances <= config['range_max_m'])
                 & (hits[:, 2] >= config['min_height_m']) & (hits[:, 2] <= config['max_height_m'])
                 & ~np.isin(self._hit_ids, list(world._robot_geoms)))
        x, y, yaw = world.pose
        delta = hits[valid, :2] - [x, y]
        azimuth = (np.arctan2(delta[:, 1], delta[:, 0]) - yaw + math.pi) % math.tau - math.pi
        indices = np.floor((azimuth - ANGLE_MIN) / ANGLE_STEP).astype(int) % BEAMS
        ranges = np.full(BEAMS, np.inf)
        np.minimum.at(ranges, indices, np.linalg.norm(delta, axis=1))
        ranges[(ranges < config['range_min_m']) | (ranges > config['range_max_m'])] = np.inf
        return ranges
