"""An eye-level tracking camera that looks along the path behind the G1."""
from collections import deque
import math

import numpy as np


class FollowCamera:
    def __init__(self, distance, *, target_height=1.05, eye_height=1.58, match_heading=False):
        self.distance = distance
        self.target_height = target_height
        self.eye_height = eye_height
        self.path = deque()
        self.focus = None
        self.eye = None
        self.radius = distance
        self.match_heading = match_heading
        self.yaw = None

    def view(self, pose, clearance, dt):
        x, y, yaw = pose
        position = np.array([x, y])
        if self.focus is None:
            self.focus = position.copy()
            behind = position - self.distance * np.array([math.cos(yaw), math.sin(yaw)])
            self.path.extend([(0., behind), (self.distance, position.copy())])
            self.eye = behind.copy()
            self.yaw = yaw
        self.focus += -math.expm1(-dt / .14) * (position - self.focus)
        if self.match_heading:
            self.yaw += -math.expm1(-dt / .12) * math.remainder(yaw - self.yaw, math.tau)
            self.eye = self.focus - self.distance * np.array([math.cos(self.yaw), math.sin(self.yaw)])
        else:
            distance, previous = self.path[-1]
            travel = math.dist(self.focus, previous)
            if travel >= .045:
                self.path.append((distance + travel, self.focus.copy()))

            # Advance between stored samples as well, even at low walking speeds.
            arc = distance + travel - self.distance
            while len(self.path) > 2 and self.path[1][0] <= arc:
                self.path.popleft()
            d0, p0 = self.path[0]
            d1, p1 = self.path[1]
            desired = p0 + np.clip((arc - d0) / (d1 - d0), 0., 1.) * (p1 - p0)
            self.eye += -math.expm1(-dt / .12) * (desired - self.eye)

        target = np.array([*self.focus, self.target_height])
        offset = np.array([*self.eye, self.eye_height]) - target
        radius = np.linalg.norm(offset)
        direction = offset / radius
        safe_radius = clearance(target, direction, radius)
        if dt == 0 or safe_radius < self.radius:
            self.radius = safe_radius
        else:
            # Clamp immediately at a wall and ease back out as the view clears.
            self.radius += -math.expm1(-dt / .32) * (safe_radius - self.radius)
        return (target + direction * self.radius).tolist(), target.tolist()
