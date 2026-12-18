"""Sample reproducible furniture and pedestrian configurations for a route."""

from collections import Counter
import math

from .avatars import DEFAULT_AVATAR
from .furniture import FURNITURE_SIZES
from .mr_geometry import PlacementMap, _clearance
from .pedestrian_generation import PEDESTRIAN_BEHAVIORS, ROBOT_RADIUS_M, WALKING_SPEEDS, CrossingMap
from .pedestrians import PEDESTRIAN_RADIUS_M
from .suite import _nonnegative_int, _number, _object, _positive, _text, parse_avatar, parse_objects

PLACEMENTS = ('near_route', 'off_route', 'on_route')


def _counts(value, field):
    if isinstance(value, dict):
        data = _object(value, field, ('min', 'max'))
        low = _nonnegative_int(data.get('min'), f'{field}.min')
        high = _nonnegative_int(data.get('max'), f'{field}.max')
        if low > high:
            raise ValueError(f'{field}.max must be at least min')
        return low, high
    exact = _nonnegative_int(value, field)
    return exact, exact


def _choices(value, eligible, field):
    if not isinstance(value, list) or not value:
        raise ValueError(f'{field} must be a nonempty array')
    names = tuple(dict.fromkeys(_text(item, field) for item in value))
    if set(names) - set(eligible):
        raise ValueError(f'{field} must use {", ".join(eligible)}')
    return names


class SceneGenerator:
    def __init__(self, context, options, rng, *, balance=False):
        people = _object(options.get('pedestrians', {}), 'options.pedestrians',
                         ('count', 'avatar', 'behaviors', 'speeds_mps', 'clearance_m'))
        self.pedestrian_counts = _counts(people.get('count', int('pedestrians' in options)),
                                         'options.pedestrians.count')
        self.behaviors = _choices(people.get('behaviors', ['crossing']), PEDESTRIAN_BEHAVIORS,
                                  'options.pedestrians.behaviors')
        self.avatar = parse_avatar(people.get('avatar', DEFAULT_AVATAR), 'options.pedestrians.avatar')
        speeds = _object(people.get('speeds_mps', {}), 'options.pedestrians.speeds_mps', WALKING_SPEEDS)
        self.speeds = {**WALKING_SPEEDS, **{behavior: _positive(value, f'options.pedestrians.speeds_mps.{behavior}')
                                          for behavior, value in speeds.items()}}
        gap = _number(people.get('clearance_m', 0.15), 'options.pedestrians.clearance_m', minimum=0)
        self.clearance = ROBOT_RADIUS_M + PEDESTRIAN_RADIUS_M + gap
        self.explicit_behaviors = 'behaviors' in people

        objects = options.get('objects', [])
        self.random_objects = isinstance(objects, dict)
        self.object_counts = (0, 0)
        self.fixed = ()
        if self.random_objects:
            spec = _object(objects, 'options.objects', ('count', 'types', 'placement'))
            self.object_counts = _counts(spec.get('count', 1), 'options.objects.count')
            self.types = _choices(spec.get('types', ['chair', 'table', 'bin', 'box']), FURNITURE_SIZES,
                                  'options.objects.types')
            self.placement_policy = _text(spec.get('placement', 'near_route'), 'options.objects.placement')
            if self.placement_policy not in PLACEMENTS:
                raise ValueError(f'options.objects.placement must be one of {", ".join(PLACEMENTS)}')
        elif 'objects' in options:
            self.fixed = parse_objects(objects, 'options.objects')
        self.active = bool(self.pedestrian_counts[1] or self.object_counts[1])
        self.rng, self.balance = rng, balance
        self.pedestrian_counts_used = Counter()
        self.object_counts_used = Counter()
        self.behaviors_used = Counter()
        if self.active:
            placement = (context.load_placement(context.map_name, context.floor) if context.load_placement
                         else PlacementMap.from_floor(context.floor))
            self.map = CrossingMap(placement, self.fixed)

    def _furniture(self, route, start, goal):
        max_objects = self.object_counts[1]
        if not max_objects or route is None:
            return []
        placement = self.map.placement
        radii = {kind: math.hypot(*FURNITURE_SIZES[kind][:2]) / 2 for kind in self.types}
        masks = {kind: _clearance(self.map.free, placement.resolution, radius + 0.04)
                 for kind, radius in radii.items()}
        stations = list(self.map.stations(route, start, goal))
        self.rng.shuffle(stations)
        placed = []
        for point, direction, normal in stations:
            kinds = list(self.types)
            self.rng.shuffle(kinds)
            for kind in kinds:
                radius = radii[kind]
                clearance = ROBOT_RADIUS_M + radius
                if self.placement_policy == 'on_route':
                    candidates = [point] if self.map.has_local_detour(point, direction, normal, clearance) else []
                else:
                    gap = 0.12 if self.placement_policy == 'near_route' else 0.85
                    candidates = [point + side * (clearance + gap) * normal for side in (-1, 1)]
                    self.rng.shuffle(candidates)
                for xy in candidates:
                    if not self.map.point_is_free(xy, masks[kind]):
                        continue
                    if min(math.dist(xy, start), math.dist(xy, goal)) < clearance + 0.30:
                        continue
                    if self.placement_policy != 'on_route' and min(math.dist(xy, p) for p in route) < clearance:
                        continue
                    if any(math.dist(xy, (obj['x_m'], obj['y_m'])) < radius + radii[obj['type']] + 0.12
                           for obj in placed):
                        continue
                    placed.append({'type': kind, 'id': f'object-{len(placed) + 1:02d}',
                                   'x_m': float(xy[0]), 'y_m': float(xy[1]),
                                   'yaw_deg': math.degrees(math.atan2(direction[1], direction[0]))})
                    break
                else:
                    continue
                break
            if len(placed) == max_objects:
                break
        return placed

    def plan(self, start, goal):
        if not self.active:
            return (), ()
        route = self.map.route(start, goal)
        objects = self._furniture(route, start, goal)
        min_people, max_people = self.pedestrian_counts
        for count in range(len(objects), self.object_counts[0] - 1, -1):
            furniture = objects[:count]
            corridor = self.map if not furniture else CrossingMap(self.map.placement, parse_objects(furniture))
            path = route if not furniture else corridor.route(start, goal)
            if path is None and (furniture or min_people):
                continue
            if not max_people or path is None:
                return furniture, ()
            if self.behaviors == ('crossing',):
                slots = tuple((crossing,) for crossing in corridor.crossings(start, goal, max_people, route=path))
            else:
                slots = corridor.pedestrian_slots(path, start, goal, self.behaviors, max_people, self.clearance)
            if len(slots) >= min_people:
                return furniture, slots
        return None

    def _count(self, bounds, capacity, used):
        choices = range(bounds[0], min(bounds[1], capacity) + 1)
        if len(choices) == 1:
            value = choices[0]
        else:
            if self.balance:
                least = min(used[item] for item in choices)
                choices = [item for item in choices if used[item] == least]
            value = self.rng.choice(choices)
        used[value] += 1
        return value

    def populate(self, plan):
        furniture, slots = plan
        count = self._count(self.object_counts, len(furniture), self.object_counts_used)
        objects = self.rng.sample(furniture, count) if count else []
        count = self._count(self.pedestrian_counts, len(slots), self.pedestrian_counts_used)
        selected = sorted(self.rng.sample(range(len(slots)), count)) if count else ()
        people = []
        for index, slot in enumerate(selected, 1):
            choices = slots[slot]
            if self.balance and len(choices) > 1:
                usage = min(self.behaviors_used[item.behavior] for item in choices)
                choices = [item for item in choices if self.behaviors_used[item.behavior] == usage]
            choice = choices[0] if len(choices) == 1 else self.rng.choice(choices)
            kind = choice.behavior
            person = choice.pedestrian(index, self.avatar, self.rng, self.speeds.get(kind, 0))
            if self.explicit_behaviors:
                person['behavior'] = kind
            self.behaviors_used[kind] += 1
            people.append(person)
        return objects, people
