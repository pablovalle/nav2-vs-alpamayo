"""Geometric depth sampling from the G1 head camera's calibrated position."""

import math

import numpy as np

from rcpt_robot_interface.depth_cloud import drop_body


CAMERA_OFFSET_M = np.array([0.05, 0.0, 1.244])
CAMERA_PITCH_RAD = math.radians(56.1)
HORIZONTAL_FOV_DEG = 87.0
VERTICAL_FOV_DEG = 58.0
IMAGE_WIDTH = 64
IMAGE_HEIGHT = 48
MAX_RANGE_M = 3.0


def _camera_rays():
    """Sample the pinhole image in the robot frame, with x forward and z up."""
    half_width = math.tan(math.radians(HORIZONTAL_FOV_DEG / 2))
    half_height = math.tan(math.radians(VERTICAL_FOV_DEG / 2))
    y, z = np.meshgrid(np.linspace(-half_width, half_width, IMAGE_WIDTH),
                      np.linspace(-half_height, half_height, IMAGE_HEIGHT))
    c, s = math.cos(CAMERA_PITCH_RAD), math.sin(CAMERA_PITCH_RAD)
    directions = np.column_stack((c + s * z.ravel(), y.ravel(), -s + c * z.ravel()))
    return directions / np.linalg.norm(directions, axis=1, keepdims=True)


class HeadDepthCamera:
    def __init__(self):
        self._rays = _camera_rays()
        self._world_rays = self._rays.copy()
        self._hit_ids = np.empty(len(self._rays), dtype=np.int32)
        self._distances = np.empty(len(self._rays))
        # The simulator has a flat floor at z=0. Its returns let Nav2 clear
        # a footprint after an object or person moves away.
        self._ground = CAMERA_OFFSET_M[2] / -self._rays[:, 2]

    def points(self, world):
        """Nearest visible surfaces and floor returns in base_footprint."""
        x, y, yaw = world.pose
        c, s = math.cos(yaw), math.sin(yaw)
        origin = np.array([x + c * CAMERA_OFFSET_M[0], y + s * CAMERA_OFFSET_M[0], CAMERA_OFFSET_M[2]])
        self._world_rays[:, 0] = c * self._rays[:, 0] - s * self._rays[:, 1]
        self._world_rays[:, 1] = s * self._rays[:, 0] + c * self._rays[:, 1]
        world.raycast(origin, self._world_rays, self._hit_ids, self._distances, MAX_RANGE_M)
        ranges = np.minimum(self._ground, np.where(self._distances >= 0, self._distances, np.inf))
        valid = (ranges >= 0.2) & (ranges <= MAX_RANGE_M)
        hits = CAMERA_OFFSET_M + ranges[valid, None] * self._rays[valid]
        return drop_body(hits, 0.45).astype('<f4')
