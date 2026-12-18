"""Pedestrians that walk to a goal and react to the robot, each other and walls: a social force model.

Pure logic, no MuJoCo. After Helbing & Molnár (1995), with two changes that matter for meeting a robot:
- Anticipation: the repulsion from another agent is taken at the point of closest approach within the next
  `anticipation_s` at the current velocities, weighted down by how far in the future that is (exp(-t / urgency_s)),
  as in time-to-collision models (e.g. Karamouzas et al. 2014): a person starts to veer for an oncoming robot
  3-4 m away instead of when it is already close.
- Sidestep to the right: a symmetric head-on meeting gives the classic model no sideways push at all (people walk into
  each other and stop). When the other is ahead and closing, part of the repulsion pushes to the walker's right, the
  local convention (Spain), so two people, or a person and a robot standing in the way, pass each other left to left;
  when the other is clearly ahead-right (`ahead_band_m`), the walker steps left instead, away from them.

People keep more distance from the robot than from each other (`robot_range_m`); `react_to_robot=False` makes a walker
ignore it (a person looking at their phone; for testing that the robot itself never touches anyone). Speeds and
ranges are typical published values, not fitted to people around this robot; recordings of real crossings will tell.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

Vec = tuple[float, float]


@dataclass(frozen=True)
class SocialForceParams:
    radius_m: float = 0.23             # the simulated pedestrian's capsule
    tau_s: float = 0.5                 # time to reach the desired velocity
    max_speed_factor: float = 1.3      # cap on speed relative to the preferred one
    person_strength: float = 2.1       # m/s^2 at contact
    person_range_m: float = 0.3
    robot_strength: float = 3.0
    robot_range_m: float = 0.5         # people keep further away from a robot
    wall_strength: float = 5.0
    wall_range_m: float = 0.12
    wall_probe_m: float = 1.0          # walls further than this are ignored
    anisotropy: float = 0.4            # weight of what is behind relative to what is ahead (1 = no difference)
    anticipation_s: float = 3.0
    urgency_s: float = 1.5             # a closest approach t seconds ahead counts exp(-t / urgency_s)
    sidestep: float = 0.6              # share of the repulsion turned to the walker's right when meeting head-on
    ahead_band_m: float = 0.25         # someone further than this to my right is passed on their left instead
    arrive_m: float = 0.3              # a route point counts as reached within this distance


def _sub(a: Vec, b: Vec) -> Vec:
    return a[0] - b[0], a[1] - b[1]


def _norm(a: Vec) -> float:
    return math.hypot(a[0], a[1])


@dataclass
class Agent:
    """Another body a walker reacts to: position, velocity (world frame), radius."""
    position: Vec
    velocity: Vec
    radius_m: float


class Walker:
    def __init__(self, route: list[tuple[float, float, float]], speed_mps: float, *, react_to_robot: bool = True,
                 params: SocialForceParams | None = None):
        """route: (x, y, wait_s) points; the walker starts at the first and stands `wait_s` at each point it reaches."""
        if len(route) < 2:
            raise ValueError('a walking route needs at least two points')
        self.p = params or SocialForceParams()
        self.route = route
        self.speed = speed_mps
        self.react_to_robot = react_to_robot
        self.position: Vec = (route[0][0], route[0][1])
        self.velocity: Vec = (0.0, 0.0)
        first = _sub(route[1][:2], route[0][:2])
        self.yaw = math.atan2(first[1], first[0])
        self.target = 1
        self.waiting_until: float | None = None
        self.completed = False
        self.walked_m = 0.0

    def desired_velocity(self, time_s: float) -> Vec:
        if self.completed:
            return 0.0, 0.0
        if self.waiting_until is not None:
            if time_s < self.waiting_until:
                return 0.0, 0.0
            self.waiting_until = None
            self.target += 1
            if self.target >= len(self.route):
                self.completed = True
                return 0.0, 0.0
        x, y, wait = self.route[self.target]
        to_goal = _sub((x, y), self.position)
        distance = _norm(to_goal)
        if distance < self.p.arrive_m:
            last = self.target == len(self.route) - 1
            if wait > 0:
                self.waiting_until = time_s + wait
                return 0.0, 0.0
            if last:
                self.completed = True
                return 0.0, 0.0
            self.target += 1
            return self.desired_velocity(time_s)
        # Slow down over the last metre before a stop.
        stopping = wait > 0 or self.target == len(self.route) - 1
        speed = self.speed * (min(1.0, distance) if stopping else 1.0)
        return to_goal[0] / distance * speed, to_goal[1] / distance * speed

    def _repulsion(self, other: Agent, strength: float, reach: float, heading: Vec) -> Vec:
        p = self.p
        rel = _sub(self.position, other.position)                 # from the other to me
        rel_v = _sub(self.velocity, other.velocity)
        speed2 = rel_v[0] ** 2 + rel_v[1] ** 2
        t = 0.0 if speed2 < 1e-9 else max(0.0, min(p.anticipation_s, -(rel[0] * rel_v[0] + rel[1] * rel_v[1]) / speed2))
        future = (rel[0] + rel_v[0] * t, rel[1] + rel_v[1] * t)    # where we will be relative to each other
        distance = max(_norm(future), 1e-3)
        n = (future[0] / distance, future[1] / distance)
        magnitude = strength * math.exp((p.radius_m + other.radius_m - distance) / reach) * math.exp(-t / p.urgency_s)
        # Anisotropy: what is ahead (along my heading) counts more than what is behind.
        to_other = _sub(other.position, self.position)
        d_now = max(_norm(to_other), 1e-3)
        cos_phi = (heading[0] * to_other[0] + heading[1] * to_other[1]) / d_now
        weight = p.anisotropy + (1 - p.anisotropy) * (1 + cos_phi) / 2
        fx, fy = n[0] * magnitude * weight, n[1] * magnitude * weight
        # The push is taken at the predicted closest approach; when that lies beyond the other body (about to walk through
        # it) it would point forward and drive the walker into it. A repulsion may slow or deflect, never speed up.
        forward = fx * heading[0] + fy * heading[1]
        if forward > 0:
            fx, fy = fx - forward * heading[0], fy - forward * heading[1]
        closing = rel[0] * rel_v[0] + rel[1] * rel_v[1] < 0
        if cos_phi > 0 and closing:
            # Step to the right (the local convention) when the other is about dead ahead; when they are clearly to one
            # side, step away from that side (stepping right into someone ahead-right walks into them).
            right = (heading[1], -heading[0])
            lateral = to_other[0] * right[0] + to_other[1] * right[1]        # > 0: the other is on my right
            side = -1.0 if lateral > p.ahead_band_m else 1.0
            fx += side * right[0] * magnitude * weight * p.sidestep * cos_phi
            fy += side * right[1] * magnitude * weight * p.sidestep * cos_phi
        return fx, fy

    def step(self, time_s: float, dt: float, *, robot: Agent | None = None, others: list[Agent] = (),
             walls: list[Vec] = ()) -> None:
        """Advance by dt. walls: nearby obstacle points (world frame), e.g. ray hits around the walker."""
        p = self.p
        desired = self.desired_velocity(time_s)
        speed = _norm(desired)
        heading = (desired[0] / speed, desired[1] / speed) if speed > 1e-6 else (math.cos(self.yaw), math.sin(self.yaw))
        fx = (desired[0] - self.velocity[0]) / p.tau_s
        fy = (desired[1] - self.velocity[1]) / p.tau_s
        bodies = [(o, p.person_strength, p.person_range_m) for o in others]
        if robot is not None and self.react_to_robot:
            bodies.append((robot, p.robot_strength, p.robot_range_m))
        for other, strength, reach in bodies:
            gx, gy = self._repulsion(other, strength, reach, heading)
            fx, fy = fx + gx, fy + gy
        for wall in walls:
            away = _sub(self.position, wall)
            distance = max(_norm(away), 1e-3)
            if distance < p.wall_probe_m:
                magnitude = p.wall_strength * math.exp((p.radius_m - distance) / p.wall_range_m)
                fx, fy = fx + away[0] / distance * magnitude, fy + away[1] / distance * magnitude
        vx, vy = self.velocity[0] + fx * dt, self.velocity[1] + fy * dt
        limit = p.max_speed_factor * max(self.speed, 0.1)
        v = math.hypot(vx, vy)
        if v > limit:
            vx, vy = vx / v * limit, vy / v * limit
        if (self.completed or self.waiting_until is not None) and math.hypot(vx, vy) < 0.05:
            vx = vy = 0.0   # standing still, not drifting
        self.velocity = (vx, vy)
        self.position = (self.position[0] + vx * dt, self.position[1] + vy * dt)
        self.walked_m += math.hypot(vx, vy) * dt
        if math.hypot(vx, vy) > 0.1:
            self.yaw = math.atan2(vy, vx)
