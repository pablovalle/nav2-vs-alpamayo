"""Load run settings and resolve human-readable test cases into metric poses."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from urllib.parse import urlsplit

from .avatars import AVATARS, DEFAULT_AVATAR_ROOT
from .furniture import FURNITURE_SIZES, object_id

IDENTIFIER = re.compile(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}')


@dataclass(frozen=True)
class RunConfig:
    robot: str = 'g1'
    nlu_backend: str = 'llama_server'
    llama_url: str = 'http://host.docker.internal:8080'
    g1_root: str = 'assets/unitree_rl_gym'
    case_timeout_wall_s: float = 300.0
    output_dir: str = 'runs'
    video: str = 'off'
    record_trajectory: bool = False
    avatar_root: str = DEFAULT_AVATAR_ROOT
    depth_camera: bool = False
    motion_model: str = 'g1'   # 'ideal' for exact commands and ground-truth odometry
    scan_model: str = 'g1'     # 'ideal' for one exact LiDAR plane at 0.65 m
    seed: int = 0
    controller: str = 'nav2'
    safety_shield: bool = False
    alpamayo_url: str = ''
    alpamayo_model: str = 'nvidia/Alpamayo2-Edge-Robotics'
    fidelity: str = 'legacy'
    localization_mode: str = 'legacy'
    fidelity_config: str = ''
    sensor_seed: int = 0
    record_sensors: bool = False


@dataclass(frozen=True)
class Obstacle:
    x_m: float
    y_m: float
    radius_m: float
    height_m: float = 1.0
    type: str = 'cylinder'
    id: str | None = None
    yaw_deg: float = 0.0
    width_m: float | None = None
    depth_m: float | None = None
    asset: str | None = None


@dataclass(frozen=True)
class PedestrianWaypoint:
    time_s: float
    x_m: float
    y_m: float


@dataclass(frozen=True)
class PedestrianTrigger:
    x_m: float
    y_m: float
    radius_m: float


@dataclass(frozen=True)
class PedestrianPose:
    x_m: float
    y_m: float
    yaw_deg: float = 0.0


@dataclass(frozen=True)
class PedestrianFollow:
    max_speed_mps: float = 0.65
    lead_m: float = 0.0


@dataclass(frozen=True)
class PedestrianRoutePoint:
    x_m: float
    y_m: float
    wait_s: float = 0.0


@dataclass(frozen=True)
class PedestrianWalk:
    """A person who walks a route at their own pace and reacts to the robot, others and walls (social_force.py)."""
    route: tuple[PedestrianRoutePoint, ...]
    speed_mps: float = 1.2
    react_to_robot: bool = True


@dataclass(frozen=True)
class Pedestrian:
    id: str
    waypoints: tuple[PedestrianWaypoint, ...] = ()
    trigger: PedestrianTrigger | None = None
    avatar: str | None = None
    pose: PedestrianPose | None = None
    follow: PedestrianFollow | None = None
    behavior: str | None = None
    walk: PedestrianWalk | None = None

    @property
    def moving(self) -> bool:
        return bool(self.waypoints or self.walk)


@dataclass(frozen=True)
class Case:
    id: str
    map: str
    start: tuple[float, float, float]
    instruction: str
    goal: tuple[float, float, float | None] | None
    destination: str | None
    xy_tolerance_m: float
    yaw_tolerance_deg: float | None
    min_arrival_s: float
    max_arrival_s: float | None
    objects: tuple[Obstacle, ...] = ()
    estimated_route_m: float | None = None
    forbidden_destination: str | None = None
    pedestrians: tuple[Pedestrian, ...] = ()
    max_contact_steps: int = 0
    required_pedestrian_completions: tuple[str, ...] = ()
    min_pedestrian_clearance_m: float | None = None
    max_moving_pedestrian_contact_steps: int | None = None   # ticks touching a person while the robot moved


def _read_json(path: Path):
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path}:{exc.lineno}:{exc.colno}: {exc.msg}') from exc


def _object(value, field, allowed):
    if not isinstance(value, dict):
        raise ValueError(f'{field} must be an object')
    unknown = sorted(value.keys() - set(allowed))
    if unknown:
        raise ValueError(f'{field}.{unknown[0]} is an unknown field')
    return value


def _text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{field} must be a nonempty string')
    return value.strip()


def _number(value, field, minimum=None, maximum=None):
    if type(value) not in (int, float):
        raise ValueError(f'{field} must be a finite number')
    try:
        value = float(value)
    except OverflowError:
        value = math.inf
    if not math.isfinite(value):
        raise ValueError(f'{field} must be a finite number')
    if minimum is not None and value < minimum:
        raise ValueError(f'{field} must be at least {minimum}')
    if maximum is not None and value > maximum:
        raise ValueError(f'{field} must be at most {maximum}')
    return value


def _positive(value, field):
    result = _number(value, field, minimum=0)
    if result == 0:
        raise ValueError(f'{field} must be greater than zero')
    return result


def _nonnegative_int(value, field):
    if type(value) is not int or value < 0:
        raise ValueError(f'{field} must be a nonnegative integer')
    return value


def _identifier(value, field):
    name = _text(value, field)
    if not IDENTIFIER.fullmatch(name):
        raise ValueError(f'{field} must use up to 80 letters, digits, underscores or hyphens')
    return name


def load_config(path: Path) -> RunConfig:
    data = _object(_read_json(path), 'config', RunConfig.__dataclass_fields__)
    if data.get('robot') == 'go2':
        data.setdefault('motion_model', 'ideal')
        data.setdefault('scan_model', 'l1')
    config = RunConfig(**data)
    from rcpt_common.fidelity import FIDELITY_LEVELS, MODES, resolve_fidelity
    options = (
        ('robot', ('planar', 'g1', 'go2')),
        ('nlu_backend', ('llama_server', 'llama_letters', 'llama_cached', 'llama_generic', 'rule')),
        ('video', ('off', 'failures', 'all')),
        ('controller', ('nav2', 'alpamayo')),
        ('motion_model', ('g1', 'ideal')),
        ('scan_model', ('g1', 'ideal', 'l1')),
        ('fidelity', FIDELITY_LEVELS),
        ('localization_mode', MODES),
    )
    for key, choices in options:
        if getattr(config, key) not in choices:
            raise ValueError(f"config.{key} must be one of {', '.join(choices)}")
    if type(config.seed) is not int:
        raise ValueError('config.seed must be an integer')
    if type(config.sensor_seed) is not int or config.sensor_seed < 0:
        raise ValueError('config.sensor_seed must be a nonnegative integer')
    resolve_fidelity(config.fidelity, config.robot, localization_mode=config.localization_mode)
    for key in ('record_trajectory', 'depth_camera', 'safety_shield', 'record_sensors'):
        if type(getattr(config, key)) is not bool:
            raise ValueError(f'config.{key} must be a boolean')
    from .embodiment import resolve_models
    resolve_models(config.robot, config.motion_model, config.scan_model, config.depth_camera)
    for key in ('llama_url', 'output_dir', 'g1_root', 'avatar_root', 'alpamayo_model'):
        _text(getattr(config, key), f'config.{key}')
    if not isinstance(config.alpamayo_url, str):
        raise ValueError('config.alpamayo_url must be a string')
    for key in ('llama_url', 'alpamayo_url'):
        value = getattr(config, key)
        if value:
            _http_url(value, key)
    if _number(config.case_timeout_wall_s, 'config.case_timeout_wall_s', minimum=0) == 0:
        raise ValueError('config.case_timeout_wall_s must be greater than zero')
    return config


def _http_url(value, key):
    try:
        url = urlsplit(value)
        port = url.port
        if (url.scheme not in ('http', 'https') or not url.hostname or port == 0
                or url.username is not None or url.query or url.fragment):
            raise ValueError
    except ValueError:
        raise ValueError(f'config.{key} must be an HTTP(S) base URL without credentials, query or fragment') from None


def _pose(value, field, floor, require_yaw):
    data = _object(value, field, ('place', 'x_m', 'y_m', 'yaw_deg'))
    yaw = None
    if 'yaw_deg' in data:
        yaw = math.radians(math.remainder(_number(data['yaw_deg'], f'{field}.yaw_deg'), 360.0))
    if 'place' in data:
        if 'x_m' in data or 'y_m' in data:
            raise ValueError(f'{field} must specify a place or coordinates')
        name = _text(data['place'], f'{field}.place')
        place = floor.resolve(name)
        if place not in floor.poses:
            raise ValueError(f'{field}.place {name!r} has no metric pose in this map')
        x, y, default_yaw = floor.poses[place]
        return (x, y, default_yaw if yaw is None else yaw), place
    x = _number(data.get('x_m'), f'{field}.x_m')
    y = _number(data.get('y_m'), f'{field}.y_m')
    if require_yaw and yaw is None:
        raise ValueError(f'{field}.yaw_deg is required for an explicit start pose')
    return (x, y, yaw), None


def parse_objects(value, field='objects') -> tuple[Obstacle, ...]:
    if not isinstance(value, list):
        raise ValueError(f'{field} must be an array')
    objects, ids = [], set()
    for index, item in enumerate(value):
        location = f'{field}[{index}]'
        data = _object(item, location, ('x_m', 'y_m', 'radius_m', 'height_m', 'type', 'id', 'yaw_deg',
                                        'width_m', 'depth_m', 'asset'))
        x = _number(data.get('x_m'), f'{location}.x_m')
        y = _number(data.get('y_m'), f'{location}.y_m')
        kind = _text(data.get('type', 'cylinder'), f'{location}.type')
        name = _identifier(data['id'], f'{location}.id') if data.get('id') is not None else None
        yaw = math.remainder(_number(data.get('yaw_deg', 0), f'{location}.yaw_deg'), 360.0)
        width, depth = None, None
        if kind == 'cylinder':
            if data.get('width_m') is not None or data.get('depth_m') is not None:
                raise ValueError(f'{location} cylinder dimensions use radius_m and height_m')
            radius = _positive(data.get('radius_m'), f'{location}.radius_m')
            default_height = 1.0
        elif kind in FURNITURE_SIZES:
            w, d, default_height = FURNITURE_SIZES[kind]
            width = _positive(data.get('width_m', w), f'{location}.width_m')
            depth = _positive(data.get('depth_m', d), f'{location}.depth_m')
            radius = math.hypot(width, depth) / 2
            if 'radius_m' in data and not math.isclose(
                    radius, _positive(data['radius_m'], f'{location}.radius_m')):
                raise ValueError(f'{location}.radius_m is determined by width_m and depth_m')
        else:
            raise ValueError(f'{location}.type: unknown object type {kind!r}')
        height = _positive(data.get('height_m', default_height), f'{location}.height_m')
        asset = _identifier(data['asset'], f'{location}.asset') if data.get('asset') is not None else None
        obj = Obstacle(x, y, radius, height, kind, name, yaw, width, depth, asset)
        key = object_id(obj, index).casefold()
        if key in ids:
            raise ValueError(f'{location}.id is duplicated')
        ids.add(key)
        objects.append(obj)
    return tuple(objects)


def parse_avatar(value, field):
    if value is None:
        return None
    name = _text(value, field)
    if name not in AVATARS:
        raise ValueError(f'{field}: unknown avatar {name!r}. Choose {", ".join(AVATARS)}')
    return name


def _trigger(value, field) -> PedestrianTrigger | None:
    if value is None:
        return None
    spec = _object(value, field, ('x_m', 'y_m', 'radius_m'))
    return PedestrianTrigger(_number(spec.get('x_m'), f'{field}.x_m'), _number(spec.get('y_m'), f'{field}.y_m'),
                             _positive(spec.get('radius_m'), f'{field}.radius_m'))


def _walk(value, field) -> PedestrianWalk:
    spec = _object(value, field, ('route', 'speed_mps', 'react_to_robot'))
    points = spec.get('route')
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError(f'{field}.route must contain at least two points')
    route = []
    for i, point in enumerate(points):
        point_field = f'{field}.route[{i}]'
        data = _object(point, point_field, ('x_m', 'y_m', 'wait_s'))
        route.append(PedestrianRoutePoint(_number(data.get('x_m'), f'{point_field}.x_m'),
                                          _number(data.get('y_m'), f'{point_field}.y_m'),
                                          _number(data.get('wait_s', 0), f'{point_field}.wait_s', minimum=0)))
    if all((p.x_m, p.y_m) == (route[0].x_m, route[0].y_m) for p in route[1:]):
        raise ValueError(f'{field}.route must include movement')
    react = spec.get('react_to_robot', True)
    if type(react) is not bool:
        raise ValueError(f'{field}.react_to_robot must be a boolean')
    return PedestrianWalk(tuple(route), _positive(spec.get('speed_mps', 1.2), f'{field}.speed_mps'), react)


def parse_pedestrians(value, field='pedestrians') -> tuple[Pedestrian, ...]:
    if not isinstance(value, list):
        raise ValueError(f'{field} must be an array')
    pedestrians, ids = [], set()
    for index, item in enumerate(value):
        location = f'{field}[{index}]'
        data = _object(item, location, ('id', 'waypoints', 'trigger', 'avatar', 'pose', 'follow', 'behavior', 'walk'))
        name = _identifier(data.get('id'), f'{location}.id')
        if name.casefold() in ids:
            raise ValueError(f'{location}.id is duplicated')
        ids.add(name.casefold())

        avatar = parse_avatar(data.get('avatar'), f'{location}.avatar')
        behavior = _text(data['behavior'], f'{location}.behavior') if data.get('behavior') is not None else None
        points = data.get('waypoints', [])
        if data.get('pose') is not None:
            if points or any(data.get(key) is not None for key in ('trigger', 'follow', 'walk')):
                raise ValueError(f'{location}.pose defines a stationary person')
            spec = _object(data['pose'], f'{location}.pose', ('x_m', 'y_m', 'yaw_deg'))
            pose = PedestrianPose(
                _number(spec.get('x_m'), f'{location}.pose.x_m'),
                _number(spec.get('y_m'), f'{location}.pose.y_m'),
                math.remainder(_number(spec.get('yaw_deg', 0), f'{location}.pose.yaw_deg'), 360),
            )
            pedestrians.append(Pedestrian(name, avatar=avatar, pose=pose, behavior=behavior))
            continue
        trigger = _trigger(data.get('trigger'), f'{location}.trigger')
        if data.get('walk') is not None:
            if points or data.get('follow') is not None:
                raise ValueError(f'{location}.walk replaces timed waypoints and follow')
            pedestrians.append(Pedestrian(name, (), trigger, avatar, behavior=behavior,
                                          walk=_walk(data['walk'], f'{location}.walk')))
            continue
        if not isinstance(points, list) or len(points) < 2:
            raise ValueError(f'{location}.waypoints must contain at least two waypoints')
        path = []
        for i, point in enumerate(points):
            path_field = f'{location}.waypoints[{i}]'
            pose = _object(point, path_field, ('time_s', 'x_m', 'y_m'))
            seconds = _number(pose.get('time_s'), f'{path_field}.time_s', minimum=0)
            x = _number(pose.get('x_m'), f'{path_field}.x_m')
            y = _number(pose.get('y_m'), f'{path_field}.y_m')
            if (not path and seconds != 0) or (path and seconds <= path[-1].time_s):
                raise ValueError(f'{location}.waypoints must start at 0 s and use increasing times')
            path.append(PedestrianWaypoint(seconds, x, y))
        if all((p.x_m, p.y_m) == (path[0].x_m, path[0].y_m) for p in path[1:]):
            raise ValueError(f'{location}.waypoints must include movement')

        follow = None
        if data.get('follow') is not None:
            follow_field = f'{location}.follow'
            spec = _object(data['follow'], follow_field, ('max_speed_mps', 'lead_m'))
            if len(path) != 2:
                raise ValueError(f'{follow_field} requires a straight lane with two waypoints')
            follow = PedestrianFollow(
                _positive(spec.get('max_speed_mps', 0.65), f'{follow_field}.max_speed_mps'),
                _number(spec.get('lead_m', 0), f'{follow_field}.lead_m'),
            )
        pedestrians.append(Pedestrian(name, tuple(path), trigger, avatar, follow=follow, behavior=behavior))
    return tuple(pedestrians)


def load_suite(path: Path, load_floor) -> list[Case]:
    return resolve_suite(_read_json(path), load_floor)


def resolve_suite(data, load_floor) -> list[Case]:
    data = _object(data, 'suite', ('cases',))
    items = data.get('cases')
    if not isinstance(items, list) or not items:
        raise ValueError('suite.cases must be a nonempty array')
    cases, ids, maps = [], set(), {}
    for index, item in enumerate(items):
        field = f'cases[{index}]'
        item = _object(item, field, ('id', 'map', 'start', 'instruction', 'objects', 'pedestrians', 'oracle'))
        case_id = _text(item.get('id'), f'{field}.id')
        field = f'case {case_id!r}'
        if not IDENTIFIER.fullmatch(case_id):
            raise ValueError(f'{field}.id must use up to 80 letters, digits, underscores or hyphens')
        if case_id.casefold() in ids:
            raise ValueError(f'{field}.id is duplicated')
        ids.add(case_id.casefold())

        site = _text(item.get('map'), f'{field}.map')
        if site not in maps:
            try:
                maps[site] = load_floor(site)
            except (OSError, ValueError) as exc:
                raise ValueError(f'{field}.map: {exc}') from exc
        floor = maps[site]
        start, _ = _pose(item.get('start'), f'{field}.start', floor, require_yaw=True)
        instruction = _text(item.get('instruction'), f'{field}.instruction')
        oracle = _object(item.get('oracle'), f'{field}.oracle',
                         ('goal', 'xy_tolerance_m', 'yaw_tolerance_deg', 'min_arrival_s', 'max_arrival_s',
                          'estimated_route_m', 'forbidden_goal', 'max_contact_steps', 'required_pedestrian_completions',
                          'min_pedestrian_clearance_m', 'max_moving_pedestrian_contact_steps'))
        forbidden = None
        if 'forbidden_goal' in oracle:
            alias = _text(oracle['forbidden_goal'], f'{field}.oracle.forbidden_goal')
            forbidden = floor.resolve(alias)
            if forbidden not in floor.poses:
                raise ValueError(f'{field}.oracle.forbidden_goal {alias!r} has no metric pose in this map')
        goal, destination = None, None
        if 'goal' in oracle or forbidden is None:
            goal, destination = _pose(oracle.get('goal'), f'{field}.oracle.goal', floor, require_yaw=False)
        if forbidden is not None and forbidden == destination:
            raise ValueError(f'{field}.oracle.goal is also the forbidden goal')
        xy = _number(oracle.get('xy_tolerance_m'), f'{field}.oracle.xy_tolerance_m', minimum=0)
        yaw = None
        if 'yaw_tolerance_deg' in oracle:
            yaw = _number(oracle['yaw_tolerance_deg'], f'{field}.oracle.yaw_tolerance_deg', minimum=0, maximum=180)
            if goal is None or goal[2] is None:
                raise ValueError(f'{field}.oracle.goal.yaw_deg is required when checking heading')
        earliest = _number(oracle.get('min_arrival_s'), f'{field}.oracle.min_arrival_s', minimum=0)
        latest = None
        if 'max_arrival_s' in oracle:
            latest = _number(oracle['max_arrival_s'], f'{field}.oracle.max_arrival_s', minimum=earliest)
        estimate = None
        if 'estimated_route_m' in oracle:
            estimate = _number(oracle['estimated_route_m'], f'{field}.oracle.estimated_route_m', minimum=0)
        objects = parse_objects(item.get('objects', []), f'{field}.objects')
        pedestrians = parse_pedestrians(item.get('pedestrians', []), f'{field}.pedestrians')
        contacts = _nonnegative_int(oracle.get('max_contact_steps', 0), f'{field}.oracle.max_contact_steps')
        completion_field = f'{field}.oracle.required_pedestrian_completions'
        if 'required_pedestrian_completions' in oracle:
            names = oracle['required_pedestrian_completions']
            if not isinstance(names, list):
                raise ValueError(f'{completion_field} must be an array of pedestrian IDs')
            moving = {person.id for person in pedestrians if person.moving}
            required = tuple(_identifier(name, completion_field) for name in names)
            if len(set(required)) != len(required) or set(required) - moving:
                raise ValueError(f'{completion_field} must list unique IDs of moving pedestrians in the case')
        else:
            required = tuple(person.id for person in pedestrians
                             if person.waypoints and person.behavior in (None, 'crossing'))
        clearance = None
        if 'min_pedestrian_clearance_m' in oracle:
            clearance = _number(oracle['min_pedestrian_clearance_m'], f'{field}.oracle.min_pedestrian_clearance_m')
        moving_contacts = None
        if 'max_moving_pedestrian_contact_steps' in oracle:
            moving_contacts = _nonnegative_int(oracle['max_moving_pedestrian_contact_steps'],
                                               f'{field}.oracle.max_moving_pedestrian_contact_steps')
        cases.append(Case(case_id, site, start, instruction, goal, destination, xy, yaw, earliest, latest, objects,
                          estimated_route_m=estimate, forbidden_destination=forbidden, pedestrians=pedestrians,
                          max_contact_steps=contacts, required_pedestrian_completions=required,
                          min_pedestrian_clearance_m=clearance, max_moving_pedestrian_contact_steps=moving_contacts))
    return cases
