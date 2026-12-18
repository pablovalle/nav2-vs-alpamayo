"""The small data contract shared by generators and simulator adapters."""

from copy import deepcopy
from dataclasses import dataclass


class Inapplicable(ValueError):
    """The scenario does not meet the preconditions of this relation."""


@dataclass(frozen=True)
class Trial:
    case: dict
    return_case: dict | None = None
    speed_mps: float | None = None


@dataclass(frozen=True)
class StudySettings:
    calibration_repeats: int = 2
    path_tolerance_m: float = 0.45
    time_tolerance_s: float = 1.0
    speed_tolerance_mps: float = 0.02
    robot_radius_m: float = 0.32
    obstacle_radius_m: float = 0.25
    obstacle_min_clearance_m: float = 0.05
    off_path_buffer_m: float = 2.0
    faster_speed_mps: float = 0.55
    calibration_factor: float = 1.2


def variant(case, relation):
    result = deepcopy(case)
    result['id'] += '-' + relation.lower()
    return result


def with_obstacle(case, resolved, path, placement, settings, *, relation, on_path):
    obstacle = placement.obstacle(resolved, path, settings, on_path=on_path)
    if obstacle is None:
        location = 'blocking the route with a feasible detour' if on_path else 'outside the route buffer'
        raise Inapplicable(f'no valid cylinder placement {location}')
    copy = variant(case, relation)
    object_id = 'metamorphic-' + relation.lower()
    existing = {item.get('id') for item in copy.get('objects', [])}
    while object_id in existing:
        object_id += '-added'
    copy.setdefault('objects', []).append({**obstacle, 'id': object_id})
    return Trial(copy)
