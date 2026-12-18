"""Find pedestrian positions and paths around an estimated navigation route."""

from dataclasses import dataclass
import math

import numpy as np

from rcpt_routing.astar import astar

from .mr_geometry import _clearance
from .pedestrians import PEDESTRIAN_RADIUS_M

ROBOT_RADIUS_M = 0.32
CROSSING_SPEED_MPS = 0.65
CROSSING_PAUSE_S = 2.3
WALKING_SPEEDS = {
    'crossing': CROSSING_SPEED_MPS,
    'background_walker': 0.55,
    'close_passer': 0.65,
    'alongside': 0.65,
    'overtake': 1.15,
    'slow_ahead': 0.26,
}
STATIC_BEHAVIORS = ('static_bystander', 'static_blocker')
PEDESTRIAN_BEHAVIORS = (*WALKING_SPEEDS, *STATIC_BEHAVIORS)


@dataclass(frozen=True)
class Crossing:
    center: tuple[float, float]
    sides: tuple[tuple[float, float], tuple[float, float]]
    radius_m: float

    behavior = 'crossing'

    @property
    def points(self):
        return self.sides

    def pedestrian(self, index, avatar, rng, speed=CROSSING_SPEED_MPS):
        start, end = self.sides if rng.randrange(2) else self.sides[::-1]
        approach_s = max(0.001, round(math.dist(start, self.center) / speed, 3))
        resume_s = round(approach_s + CROSSING_PAUSE_S, 3)
        finish_s = resume_s + max(0.001, round(math.dist(end, self.center) / speed, 3))
        finish_s = round(finish_s, 3)
        result = {
            'id': f'pedestrian-{index:02d}',
            'trigger': {'x_m': self.center[0], 'y_m': self.center[1], 'radius_m': self.radius_m},
            'waypoints': [
                {'time_s': t, 'x_m': point[0], 'y_m': point[1]}
                for t, point in zip((0, approach_s, resume_s, finish_s), (start, self.center, self.center, end))
            ],
        }
        if avatar is not None:
            result['avatar'] = avatar
        return result


@dataclass(frozen=True)
class PedestrianPath:
    behavior: str
    points: tuple[tuple[float, float], ...]
    yaw_deg: float
    trigger: dict | None

    def pedestrian(self, index, avatar, _rng, speed):
        case = {'id': f'pedestrian-{index:02d}'}
        if avatar is not None:
            case['avatar'] = avatar
        if len(self.points) == 1:
            x, y = self.points[0]
            case['pose'] = {'x_m': x, 'y_m': y, 'yaw_deg': self.yaw_deg}
            return case

        if self.trigger:
            case['trigger'] = self.trigger
        if self.behavior == 'alongside':
            case['follow'] = {'max_speed_mps': speed, 'lead_m': 0.0}
        time_s = 0.0
        route = [_waypoint(self.points[0], time_s)]
        for index, (start, end) in enumerate(zip(self.points, self.points[1:])):
            time_s += math.dist(start, end) / speed
            route.append(_waypoint(end, time_s))
            if self.behavior == 'slow_ahead' and index == 0:
                time_s += 1.5
                route.append(_waypoint(end, time_s))
        case['waypoints'] = route
        return case


def _waypoint(point, time_s):
    return {'time_s': time_s, 'x_m': point[0], 'y_m': point[1]}


def _xy(point):
    return tuple(map(float, point))


class CrossingMap:
    def __init__(self, placement, objects):
        self.placement = placement
        free = placement.without_objects(objects)
        self.footable = _clearance(free, placement.resolution, PEDESTRIAN_RADIUS_M + 0.03)
        self.free = free
        self.drivable = _clearance(free, placement.resolution, ROBOT_RADIUS_M)
        self.grid = [row.tobytes().decode('ascii') for row in np.where(self.drivable, 46, 35).astype(np.uint8)]
        self.rows, self.cols = np.nonzero(self.drivable)
        self.positions = placement.xy(self.rows, self.cols)

    def _nearby_cell(self, point):
        if not len(self.positions):
            return None
        distances = np.linalg.norm(self.positions - point, axis=1)
        index = int(np.argmin(distances))
        # The arrival pose can be at the edge of the robot's clearance band.
        if distances[index] > 0.45:
            return None
        return int(self.cols[index]), int(self.rows[index])

    def point_is_free(self, point, mask):
        col, row = self.placement.cell(point)
        return 0 <= row < mask.shape[0] and 0 <= col < mask.shape[1] and mask[row, col]

    def _walkable(self, begin, end, mask=None):
        if mask is None:
            mask = self.footable
        samples = math.ceil(math.dist(begin, end) / (self.placement.resolution / 2)) + 1
        return all(self.point_is_free(point, mask) for point in np.linspace(begin, end, samples))

    def route(self, start, goal):
        start_cell, goal_cell = self._nearby_cell(start), self._nearby_cell(goal)
        if start_cell is None or goal_cell is None:
            return None
        cells = astar(self.grid, start_cell, goal_cell)
        if not cells:
            return None
        cols, rows = np.asarray(cells).T
        return self.placement.xy(rows, cols)

    def stations(self, route, start, goal):
        window = max(1, round(0.6 / self.placement.resolution))
        stride = max(1, round(0.35 / self.placement.resolution))
        for i in range(window, len(route) - window, stride):
            point = route[i]
            if min(math.dist(point, start), math.dist(point, goal)) < 1.05:
                continue
            dx, dy = route[i + window] - route[i - window]
            length = math.hypot(dx, dy)
            if length:
                yield point, np.array((dx, dy)) / length, np.array((-dy, dx)) / length

    def crossings(self, start, goal, count, *, route=None):
        if route is None:
            route = self.route(start, goal)
        if route is None:
            return ()
        candidates = []
        for point, _, normal in self.stations(route, start, goal):
            if count > 1 and any(math.dist(point, crossing.center) < 3.0 for crossing in candidates):
                continue
            for half_width in (0.85, 0.70):
                begin, end = point - half_width * normal, point + half_width * normal
                # Keep the waiting and finishing positions clear of the nominal path.
                clearance = ROBOT_RADIUS_M + PEDESTRIAN_RADIUS_M + 0.08
                if min(np.linalg.norm(route - side, axis=1).min() for side in (begin, end)) < clearance:
                    continue
                if self._walkable(begin, end):
                    radius = min(2.05, math.dist(point, start) - 0.25)
                    candidates.append(Crossing(_xy(point), (_xy(begin), _xy(end)), radius))
                    break
        return tuple(candidates)

    def has_local_detour(self, point, direction, normal, clearance):
        distance = clearance + 0.15
        start, end = point - distance * direction, point + distance * direction
        for side in (-1, 1):
            shift = side * distance * normal
            path = (start, start + shift, end + shift, end)
            if all(self._walkable(a, b, self.drivable) for a, b in zip(path, path[1:])):
                return True
        return False

    def _parallel_paths(self, behavior, point, direction, normal, offset):
        """Yield positions in local corridor coordinates for the requested behavior."""
        left = point + offset * normal
        right = point - offset * normal
        if behavior == 'static_bystander':
            return ((left,), (right,))
        if behavior == 'static_blocker':
            if self.has_local_detour(point, direction, normal, ROBOT_RADIUS_M + PEDESTRIAN_RADIUS_M):
                return ((point,),)
            return ()
        if behavior == 'slow_ahead':
            ahead = point + 1.25 * direction
            return tuple((point, ahead, ahead + shift) for shift in (offset * normal, -offset * normal))

        before, after = point - 1.20 * direction, point + 1.20 * direction
        if behavior == 'close_passer':
            before, after = after, before
        if behavior == 'overtake':
            before = point - 1.45 * direction
        return tuple((before + shift, after + shift) for shift in (left - point, right - point))

    def _valid_positions(self, points, route, start, goal, clearance=None):
        if any(min(math.dist(p, start), math.dist(p, goal)) < 0.80 for p in points):
            return False
        if len(points) == 1:
            return (self.point_is_free(points[0], self.footable) and
                    (clearance is None or np.linalg.norm(route - points[0], axis=1).min() >= clearance))
        for a, b in zip(points, points[1:]):
            if not self._walkable(a, b):
                return False
            if clearance is not None:
                sample_count = math.ceil(math.dist(a, b) / 0.10) + 1
                distances = np.linalg.norm(np.linspace(a, b, sample_count)[:, None] - route, axis=2)
                if distances.min() < clearance:
                    return False
        return True

    def pedestrian_slots(self, route, start, goal, behaviors, count, clearance):
        """Choose spaced stations. Each station retains every feasible behavior for sampling."""
        if route is None or not count:
            return ()
        crossings = {}
        if 'crossing' in behaviors:
            crossings = {item.center: item for item in self.crossings(start, goal, 1, route=route)}
        slots = []
        for point, direction, normal in self.stations(route, start, goal):
            choices = [crossings[_xy(point)]] if _xy(point) in crossings else []
            yaw = math.degrees(math.atan2(direction[1], direction[0]))
            for behavior in behaviors:
                if behavior == 'crossing':
                    continue
                offset = clearance + (0.35 if behavior in ('static_bystander', 'background_walker') else 0.08)
                path_clearance = clearance if behavior not in ('static_blocker', 'slow_ahead') else None
                trigger = None
                if behavior not in (*STATIC_BEHAVIORS, 'background_walker'):
                    radius = min(1.0 if behavior == 'overtake' else 1.80, math.dist(point, start) - 0.25)
                    trigger = {'x_m': float(point[0]), 'y_m': float(point[1]), 'radius_m': radius}
                for points in self._parallel_paths(behavior, point, direction, normal, offset):
                    if self._valid_positions(points, route, start, goal, path_clearance):
                        choices.append(PedestrianPath(behavior, tuple(map(_xy, points)), yaw, trigger))
            if choices:
                extent = max(math.dist(point, p) for choice in choices for p in choice.points) + PEDESTRIAN_RADIUS_M
                if count == 1 or all(math.dist(point, center) >= extent + radius + 0.10 for center, radius, _ in slots):
                    slots.append((point, extent, tuple(choices)))
        return tuple(choices for _, _, choices in slots)
