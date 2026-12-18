"""Build ordinary harness cases with built-in strategies or a local Python generator."""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from importlib import import_module
from itertools import cycle, islice
import math
from random import Random
from typing import Callable, TYPE_CHECKING

from .suite import _number, _object, _text, resolve_suite

if TYPE_CHECKING:
    from rcpt_common.floor_map import FloorMap

    from .mr_geometry import PlacementMap


@dataclass(frozen=True)
class GenerationContext:
    map_name: str
    floor: FloorMap
    escort_goals: tuple[str, ...]
    count: int
    rng: Random
    options: dict
    load_placement: Callable[[str, FloorMap], PlacementMap] | None = None


def _places(context, key, eligible):
    chosen = eligible
    if key in context.options:
        values = context.options[key]
        if not isinstance(values, list) or not values:
            raise ValueError(f'options.{key} must be a nonempty array of place names')
        chosen = set()
        for index, value in enumerate(values):
            field = f'options.{key}[{index}]'
            place = context.floor.resolve(_text(value, field))
            if place not in eligible:
                raise ValueError(f'{field} {value!r} is not an eligible place on {context.map_name!r}')
            chosen.add(place)
    by_position = {}
    for place in sorted(chosen):
        by_position.setdefault(context.floor.poses[place][:2], place)
    return list(by_position.values())


def _place_cases(context, name, select):
    from rcpt_routing.planner import plan_route

    from .scenario_generation import SceneGenerator

    options = _object(context.options, 'options',
                      ('starts', 'goals', 'instruction_templates', 'oracle', 'objects', 'timing', 'pedestrians'))
    starts = _places(context, 'starts', context.floor.poses)
    goals = _places(context, 'goals', context.escort_goals)
    poses = context.floor.poses
    pairs = [(start, goal) for start in starts for goal in goals if poses[start][:2] != poses[goal][:2]]
    if not pairs:
        raise ValueError('no distinct start and escort goal are available for this map and selection')

    templates = options.get('instruction_templates', ['Take me to {destination}.'])
    if not isinstance(templates, list) or not templates:
        raise ValueError('options.instruction_templates must be a nonempty array')
    templates = [_text(template, f'options.instruction_templates[{i}]') for i, template in enumerate(templates)]
    if any('{destination}' not in template for template in templates):
        raise ValueError('each instruction template must include {destination}')
    oracle = {'xy_tolerance_m': 0.60, 'min_arrival_s': 0}
    oracle.update(_object(options.get('oracle', {}), 'options.oracle',
                          ('xy_tolerance_m', 'min_arrival_s', 'max_arrival_s', 'yaw_tolerance_deg',
                           'max_contact_steps')))
    minimum = _number(oracle['min_arrival_s'], 'options.oracle.min_arrival_s', minimum=0)
    timing = _object(options.get('timing', {}), 'options.timing', ('reference_speed_mps', 'slack_factor', 'overhead_s'))
    speed = _number(timing.get('reference_speed_mps', 0.45), 'options.timing.reference_speed_mps', minimum=0)
    if speed == 0:
        raise ValueError('options.timing.reference_speed_mps must be greater than zero')
    slack = _number(timing.get('slack_factor', 1.30), 'options.timing.slack_factor', minimum=1)
    overhead = _number(timing.get('overhead_s', 10), 'options.timing.overhead_s', minimum=0)

    scene_rng = Random(0)
    scene_rng.setstate(context.rng.getstate())
    scenes = SceneGenerator(context, options, scene_rng, balance=(name == 'coverage'))
    plans = {}
    if scenes.active:
        for start, goal in pairs:
            plan = scenes.plan(poses[start][:2], poses[goal][:2])
            if plan is not None:
                plans[start, goal] = plan
        pairs = list(plans)
        if not pairs:
            count = scenes.pedestrian_counts[0]
            requirement = (f'{count} pedestrian crossing(s)' if scenes.behaviors == ('crossing',)
                           else f'{count} pedestrian(s)')
            if scenes.random_objects:
                requirement += f' and {scenes.object_counts[0]} object(s)'
            raise ValueError(f'no selected route on {context.map_name!r} has space for {requirement}')

    @lru_cache(maxsize=None)
    def estimate_route_m(start, goal):
        direct = math.dist(poses[start][:2], poses[goal][:2])
        route = plan_route(context.floor, start, goal)
        return max(direct, route.distance_m) if route.success else direct

    for index, (start, goal) in enumerate(select(pairs), start=1):
        destination = context.floor.names.get(goal, {}).get('en', goal.replace('_', ' '))
        route_m = estimate_route_m(start, goal)
        case_oracle = {**oracle, 'goal': {'place': goal}, 'estimated_route_m': route_m}
        objects, people = scenes.populate(plans.get((start, goal), ((), ())))
        crossing_ids = [person['id'] for person in people if person.get('behavior', 'crossing') == 'crossing']
        if scenes.explicit_behaviors:
            case_oracle['required_pedestrian_completions'] = crossing_ids
        if 'max_arrival_s' not in case_oracle:
            travel_s = max(route_m / speed, minimum)
            crossing_s = sum(person['waypoints'][-1]['time_s'] for person in people
                             if person.get('behavior', 'crossing') in ('crossing', 'slow_ahead'))
            deadline = _number(overhead + slack * travel_s + crossing_s, 'generated max_arrival_s')
            case_oracle['max_arrival_s'] = math.ceil(deadline)
        case = {
            'id': f'{name}-{index:04d}',
            'map': context.map_name,
            'start': {'place': start},
            'instruction': context.rng.choice(templates).replace('{destination}', destination),
            'oracle': case_oracle,
        }
        if 'objects' in options:
            case['objects'] = objects if scenes.random_objects else options['objects']
        if people:
            case['pedestrians'] = people
        yield case


def random_cases(context: GenerationContext):
    """Sample valid directed pairs uniformly with replacement."""
    return _place_cases(context, 'random', lambda pairs: (context.rng.choice(pairs) for _ in range(context.count)))


def _coverage_order(pairs):
    """Cover both roles with the fewest pairs, then include every remaining pair."""
    neighbors = {}
    for start, goal in pairs:
        neighbors.setdefault(start, []).append(goal)
    matched = {}

    def assign(start, visited):
        for goal in neighbors[start]:
            if goal in visited:
                continue
            visited.add(goal)
            if goal not in matched or assign(matched[goal], visited):
                matched[goal] = start
                return True
        return False

    # A maximum matching first covers two new endpoints per case. Each remaining
    # uncovered endpoint can then be added with one more case.
    for start in neighbors:
        assign(start, set())
    order = [(start, goal) for goal, start in matched.items()]
    seen_starts, seen_goals = set(matched.values()), set(matched)
    for start, goal in pairs:
        if start not in seen_starts or goal not in seen_goals:
            order.append((start, goal))
            seen_starts.add(start)
            seen_goals.add(goal)
    used = set(order)
    order.extend(pair for pair in pairs if pair not in used)
    return order


def coverage_cases(context: GenerationContext):
    """Prioritize distinct starts and goals, then distinct directed pairs."""
    def select(pairs):
        context.rng.shuffle(pairs)
        return islice(cycle(_coverage_order(pairs)), context.count)

    return _place_cases(context, 'coverage', select)


BUILTINS = {'random': random_cases, 'coverage': coverage_cases}


def _generator(name):
    if name in BUILTINS:
        return BUILTINS[name]
    module, sep, function = name.partition(':')
    if not (module and sep and function):
        raise ValueError(f'unknown generator {name!r}. Use random, coverage or module:function')
    try:
        entry = getattr(import_module(module), function)
    except (ImportError, AttributeError) as exc:
        raise ValueError(f'cannot load generator {name!r}: {exc}') from exc
    if not callable(entry):
        raise ValueError(f'generator {name!r} must be callable')
    return entry


def generate_suite(data, load_catalog, *, load_placement=None):
    """Return the suite JSON and the cases resolved by the harness validator."""
    request = _object(data, 'generation config', ('generator', 'map', 'count', 'seed', 'options'))
    name = _text(request.get('generator'), 'generator')
    map_name = _text(request.get('map'), 'map')
    count, seed = request.get('count'), request.get('seed', 0)
    if type(count) is not int or count < 1:
        raise ValueError('count must be a positive integer')
    if type(seed) is not int:
        raise ValueError('seed must be an integer')
    options = request.get('options', {})
    if not isinstance(options, dict):
        raise ValueError('options must be an object')
    floor, goals = load_catalog(map_name)
    context = GenerationContext(map_name, floor, goals, count, Random(seed), options, load_placement)
    generator = _generator(name)
    cases = list(islice(generator(context), count))
    if len(cases) != count:
        raise ValueError(f'generator {name!r} produced {len(cases)} cases, expected {count}')
    suite = {'cases': cases}
    resolved = resolve_suite(suite, lambda site: load_catalog(site)[0])
    return suite, resolved
