"""Pedestrian waypoints and triggers in the surveyed metric frame."""
from bisect import bisect_right
import math


def _initial_heading(waypoints):
    return next((math.atan2(b.y_m - a.y_m, b.x_m - a.x_m)
                 for a, b in zip(waypoints, waypoints[1:]) if (a.x_m, a.y_m) != (b.x_m, b.y_m)), 0.0)


class PedestrianMotion:
    """Hold a pose, interpolate a timed walk, or pace the robot along a lane."""

    def __init__(self, person):
        self.id = person.id
        start = person.pose or person.waypoints[0]
        yaw = math.radians(start.yaw_deg) if person.pose else _initial_heading(person.waypoints)
        self.pose = (start.x_m, start.y_m, yaw)
        self.route = person.waypoints
        self.times = tuple(waypoint.time_s for waypoint in self.route)
        self.trigger = person.trigger
        self.follow = person.follow
        self.progress_m = 0.0
        self.last_update_s = 0.0
        self.started_at = None if self.trigger else 0.0
        self.completed = False
        self.headings = []
        self.distances = [0.0]
        yaw = _initial_heading(self.route)
        for a, b in zip(self.route, self.route[1:]):
            dx, dy = b.x_m - a.x_m, b.y_m - a.y_m
            if dx or dy:
                yaw = math.atan2(dy, dx)
            self.headings.append(yaw)
            self.distances.append(self.distances[-1] + math.hypot(dx, dy))

    def advance(self, time_s, robot_xy):
        if not self.route or self.completed:
            return False
        if self.started_at is None:
            trigger = self.trigger
            if math.dist(robot_xy, (trigger.x_m, trigger.y_m)) > trigger.radius_m:
                return False
            self.started_at = time_s
            self.last_update_s = time_s

        if self.follow:
            self._follow_robot(time_s, robot_xy)
        else:
            self._walk_route(time_s)
        return True

    def _walk_route(self, time_s):
        elapsed = time_s - self.started_at
        self.completed = elapsed + 1e-9 >= self.times[-1]
        i = min(bisect_right(self.times, elapsed) - 1, len(self.route) - 2)
        start, end = self.route[i:i + 2]
        fraction = 1.0 if self.completed else (elapsed - start.time_s) / (end.time_s - start.time_s)
        x = start.x_m + fraction * (end.x_m - start.x_m)
        y = start.y_m + fraction * (end.y_m - start.y_m)
        yaw = self.headings[i]
        self._set_pose(x, y, yaw)

    def _follow_robot(self, time_s, robot_xy):
        start = self.route[0]
        yaw = self.headings[0]
        dx, dy = math.cos(yaw), math.sin(yaw)
        robot_progress = (robot_xy[0] - start.x_m) * dx + (robot_xy[1] - start.y_m) * dy
        target = min(self.distances[-1], robot_progress + self.follow.lead_m)
        step = max(0.0, min(target - self.progress_m, self.follow.max_speed_mps * (time_s - self.last_update_s)))
        self.progress_m += step
        self.last_update_s = time_s
        self.completed = self.progress_m >= self.distances[-1] - 1e-9
        self._set_pose(start.x_m + self.progress_m * dx, start.y_m + self.progress_m * dy, yaw)

    def _set_pose(self, x, y, yaw):
        self.pose = (x, y, yaw)
