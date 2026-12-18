"""When the robot stops for a person: pure logic, no ROS (planned 2026-11-25; TODO.md "People walking at the robot").

A planner that only sees where a person is makes the robot swerve after someone crossing in front (dodge left, they
walk left, dodge further left). Here people who move decide differently from things that stand:

- A moving track ahead of the robot whose closest approach to the robot is under `clear_m` within `horizon_s`
  (person at constant velocity; the robot going along its current plan at `cruise_mps`, as if it were walking now,
  so a waiting robot still sees whether going would meet them) -> the robot waits: crossing and head-on alike.
  Tracks behind the robot (overtaking, following) are left to keep their own distance, and so are people whose
  closest approach is now (moving away: someone who has just crossed, or walks ahead faster than the robot).
- A track that is not moving is an obstacle Nav2 plans around.
- The wait ends once no track has conflicted for `resume_s`, or after `max_wait_s` (then Nav2 deals with it, so two
  parties who both wait cannot block each other for ever).
- A person who made the robot wait and then stops within `standoff_m` ahead: say "Con permiso" once (`excuse_me`).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

Vec = tuple[float, float]


@dataclass(frozen=True)
class YieldParams:
    clear_m: float = 1.0          # closest approach (centre to centre minus nothing: both bodies are in it) to wait for
    horizon_s: float = 3.0
    step_s: float = 0.1
    cruise_mps: float = 0.37      # the G1's walking speed under Nav2's 0.45 m/s cruise (x0.82, g1_motion fit)
    ahead_cos: float = 0.0        # a track counts as ahead when cos(angle from the heading) > this
    resume_s: float = 1.0
    max_wait_s: float = 15.0
    standoff_m: float = 2.0
    standoff_mps: float = 0.3


@dataclass
class Person:
    id: int
    position: Vec
    velocity: Vec
    moving: bool


def _along(path: list[Vec], distance: float) -> Vec:
    """The point `distance` metres along a polyline (its end beyond it)."""
    for a, b in zip(path, path[1:]):
        seg = math.dist(a, b)
        if seg >= distance and seg > 0:
            f = distance / seg
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        distance -= seg
    return path[-1]


def path_from(path: list[Vec], robot: Vec) -> list[Vec]:
    """The plan from the point nearest the robot on (Nav2 republishes it from the robot's pose; between plans the
    robot has moved on)."""
    if not path:
        return [robot]
    i = min(range(len(path)), key=lambda k: math.dist(path[k], robot))
    return [robot, *path[i + 1:]] if i + 1 < len(path) else [robot, path[-1]]


def closest_approach(person: Person, path: list[Vec], p: YieldParams) -> tuple[float, float]:
    """(distance, time) of the closest approach within the horizon: the person at constant velocity, the robot along
    `path` (starting at its first point) at cruise speed."""
    best = (math.inf, 0.0)
    steps = int(round(p.horizon_s / p.step_s))
    for k in range(steps + 1):
        t = k * p.step_s
        rx, ry = _along(path, p.cruise_mps * t)
        px, py = person.position[0] + person.velocity[0] * t, person.position[1] + person.velocity[1] * t
        d = math.hypot(px - rx, py - ry)
        if d < best[0]:
            best = (d, t)
    return best


def conflicts(people: list[Person], robot: Vec, heading: float, path: list[Vec],
              p: YieldParams) -> list[tuple[Person, float, float]]:
    """The moving people ahead whose closest approach is under clear_m: [(person, distance, time)]."""
    hx, hy = math.cos(heading), math.sin(heading)
    out = []
    route = path_from(path, robot)
    for person in people:
        if not person.moving:
            continue
        dx, dy = person.position[0] - robot[0], person.position[1] - robot[1]
        d = math.hypot(dx, dy)
        if d > 1e-6 and (dx * hx + dy * hy) / d <= p.ahead_cos:
            continue
        dist, t = closest_approach(person, route, p)
        if dist < p.clear_m and t > 0:
            out.append((person, dist, t))
    return out


@dataclass
class Decision:
    wait: bool
    reason: str = ''
    excuse_me: bool = False


@dataclass
class YieldGate:
    """Turns the per-scan conflicts into a wait with hysteresis and a time limit, and spots standoffs."""
    p: YieldParams = field(default_factory=YieldParams)
    waiting_since: float | None = None
    last_conflict: float | None = None
    _waited_for: set = field(default_factory=set)     # ids of people the current wait is for
    _excused: set = field(default_factory=set)
    _gave_up_until: float | None = None

    def update(self, now: float, people: list[Person], robot: Vec, heading: float, path: list[Vec]) -> Decision:
        p = self.p
        found = conflicts(people, robot, heading, path, p) if path else []
        excuse = self._standoff(people, robot, heading)
        if self._gave_up_until is not None:
            if now < self._gave_up_until:
                return Decision(False, 'waited too long: leaving it to Nav2', excuse)
            self._gave_up_until = None
        if found:
            self.last_conflict = now
            self._waited_for |= {person.id for person, _, _ in found}
            if self.waiting_since is None:
                self.waiting_since = now
        if self.waiting_since is None:
            return Decision(False, '', excuse)
        if now - self.waiting_since >= p.max_wait_s:
            self._end()
            self._gave_up_until = now + p.max_wait_s   # do not start waiting again straight away
            return Decision(False, f'waited {p.max_wait_s:.0f} s: leaving it to Nav2', excuse)
        last = now if self.last_conflict is None else self.last_conflict
        if not found and now - last >= p.resume_s:
            self._end()
            return Decision(False, 'clear', excuse)
        person, dist, t = min(found, key=lambda c: c[2]) if found else (None, 0.0, 0.0)
        reason = (f'person {person.id} would pass {dist:.2f} m from the robot in {t:.1f} s' if person
                  else 'waiting for the way to stay clear')
        return Decision(True, reason, excuse)

    def _end(self):
        self.waiting_since = self.last_conflict = None
        self._waited_for = set()

    def _standoff(self, people: list[Person], robot: Vec, heading: float) -> bool:
        """A person the robot waited for now stands close ahead: say "excuse me" once for them."""
        p = self.p
        hx, hy = math.cos(heading), math.sin(heading)
        for person in people:
            if person.id not in self._waited_for or person.id in self._excused:
                continue
            dx, dy = person.position[0] - robot[0], person.position[1] - robot[1]
            d = math.hypot(dx, dy)
            ahead = d > 1e-6 and (dx * hx + dy * hy) / d > 0.5
            if ahead and d < p.standoff_m and math.hypot(*person.velocity) < p.standoff_mps:
                self._excused.add(person.id)
                return True
        return False
