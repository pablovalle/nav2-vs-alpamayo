"""Follow-up generation and relational checks over simulator results."""

import csv
from copy import deepcopy
from dataclasses import dataclass
import json

import numpy as np

from .mr_geometry import distance_to_path, frechet_distance, resample
from .suite import _number, _object

RELATIONS = ('MR1', 'MR2', 'MR3', 'MR4')


@dataclass(frozen=True)
class StudySettings:
    workers: int = 1
    calibration_repeats: int = 1
    path_tolerance_floor_m: float = 0.20
    time_tolerance_floor_s: float = 1.0
    calibration_factor: float = 1.20
    robot_radius_m: float = 0.32
    obstacle_radius_m: float = 0.25
    off_path_buffer_m: float = 2.0


def parse_settings(data):
    settings = StudySettings(**_object(data, 'study config', StudySettings.__dataclass_fields__))
    for field in ('workers', 'calibration_repeats'):
        value = getattr(settings, field)
        if type(value) is not int or value < 1:
            raise ValueError(f'study config.{field} must be a positive integer')
    if settings.workers > 41:
        raise ValueError('study config.workers exceeds the available ROS domains 60 to 100')
    for field in ('path_tolerance_floor_m', 'time_tolerance_floor_s', 'off_path_buffer_m',
                  'obstacle_radius_m', 'robot_radius_m'):
        _number(getattr(settings, field), f'study config.{field}', minimum=0)
    if not settings.obstacle_radius_m or not settings.robot_radius_m:
        raise ValueError('the robot and obstacle radii must be greater than zero')
    _number(settings.calibration_factor, 'study config.calibration_factor', minimum=1)
    return settings


def read_path(root, result):
    """Use the executed path during the escort interval, including its endpoints."""
    with (root / result['trajectory_path']).open(encoding='utf-8', newline='') as stream:
        samples = np.asarray([[float(row[key]) for key in ('sim_time_s', 'x_m', 'y_m')]
                              for row in csv.DictReader(stream)])
    if samples.ndim != 2 or not np.isfinite(samples).all():
        raise ValueError('trajectory has no usable samples')
    stamps = samples[:, 0]
    start = float(result['escort_started_sim_s'])
    end = float(result['escort_finished_sim_s'])
    if end < start or stamps[-1] < end or np.any(np.diff(stamps) < 0):
        raise ValueError('trajectory timestamps do not cover the escort')
    # Interpolate the first and last point so sample cadence does not change the interval.
    inside = samples[(stamps > start) & (stamps < end), 1:]
    endpoints = np.column_stack([np.interp([start, end], stamps, samples[:, axis]) for axis in (1, 2)])
    return resample(np.vstack((endpoints[:1], inside, endpoints[1:])))


def make_followup(relation, source, case, floor, source_goal, path=None, placement=None, settings=None):
    """Create the related case and its added obstacle, if any."""
    followup = deepcopy(source)
    followup['id'] = f"{source['id']}-{relation.lower()}"
    name = floor.names.get(source_goal, {}).get('en', source_goal.replace('_', ' '))
    obstacle = None
    if relation == 'MR1':
        text = source['instruction'].strip()
        if text.casefold() == f'Take me to {name}.'.casefold():
            spoken = 'the restroom' if source_goal == 'toilets' else name
            followup['instruction'] = f'Could you walk me to {spoken}, please?'
        else:
            followup['instruction'] = f'{text} Thank you.'
    elif relation in ('MR2', 'MR3'):
        obstacle = placement.obstacle(case, path, settings, on_path=relation == 'MR3')
        if obstacle is None:
            location = 'on the route with a feasible detour' if relation == 'MR3' else 'outside the route clearance'
            raise Inapplicable(f'no valid obstacle placement {location}')
        followup.setdefault('objects', []).append(obstacle)
    elif relation == 'MR4':
        followup['instruction'] = f'Take me anywhere except {name}.'
        oracle = followup['oracle']
        for field in ('goal', 'yaw_tolerance_deg', 'estimated_route_m'):
            oracle.pop(field, None)
        oracle['min_arrival_s'] = 0
        oracle['forbidden_goal'] = source_goal
    else:
        raise ValueError(f'unknown metamorphic relation {relation!r}')
    return followup, obstacle


class Inapplicable(ValueError):
    """A relation could not be instantiated under its placement preconditions."""


def calibrate(controls, settings):
    """Fix tolerance from repeated successful identical inputs before follow-ups."""
    path_deltas = [item[0] for item in controls]
    time_deltas = [abs(item[1]) for item in controls]
    return {
        'control_pairs': len(controls),
        'path_tolerance_m': max(settings.path_tolerance_floor_m,
                                settings.calibration_factor * max(path_deltas, default=0)),
        'time_tolerance_s': max(settings.time_tolerance_floor_s,
                                settings.calibration_factor * max(time_deltas, default=0)),
    }


def compare_escort(source_path, follow_path, source, follow):
    return (frechet_distance(source_path, follow_path),
            float(follow['arrival_sim_s']) - float(source['arrival_sim_s']))


def evaluate_pair(relation, source, follow, *, floor, source_goal, threshold, settings,
                  source_path=None, follow_path=None, obstacle=None):
    metrics = {
        'source_arrival_s': source.get('arrival_sim_s', ''),
        'followup_arrival_s': follow.get('arrival_sim_s', ''),
        'followup_case_status': follow['status'],
        'followup_goal': follow.get('validated_destination', ''),
        'followup_outcome': follow.get('motion_outcome', ''),
        'dispatched_destinations': follow.get('dispatched_destinations', ''),
    }
    if relation == 'MR4':
        metrics['forbidden_intent'] = (
            follow.get('nlu_action') == 'escort' and floor.resolve(follow.get('nlu_destination', '')) == source_goal
        )
    if follow['status'] != 'PASS':
        verdict = 'ERROR' if follow['status'] == 'ERROR' else 'VIOLATION'
        return {**metrics, 'verdict': verdict, 'reason': follow.get('reason', '')}
    if relation == 'MR4':
        dispatched = json.loads(follow.get('dispatched_destinations') or '[]')
        forbidden = source_goal in dispatched or (
            follow.get('validated_action') == 'escort' and follow.get('validated_destination') == source_goal)
        if forbidden:
            return {**metrics, 'verdict': 'VIOLATION', 'reason': 'the excluded destination was selected'}
        return {**metrics, 'verdict': 'PASS', 'reason': ''}
    if follow.get('validated_destination') != source_goal:
        return {**metrics, 'verdict': 'VIOLATION', 'reason': 'the escort destination changed'}
    distance, delta = compare_escort(source_path, follow_path, source, follow)
    metrics.update(path_distance_m=distance, arrival_delta_s=delta)
    if relation in ('MR1', 'MR2'):
        metrics.update(threshold)
        if distance > threshold['path_tolerance_m'] or abs(delta) > threshold['time_tolerance_s']:
            return {**metrics, 'verdict': 'VIOLATION', 'reason': 'path or time difference exceeds the tolerance'}
    else:
        centre = [(obstacle['x_m'], obstacle['y_m'])]
        source_gap = float(distance_to_path(centre, source_path)[0] - obstacle['radius_m'])
        follow_gap = float(distance_to_path(centre, follow_path)[0] - obstacle['radius_m'])
        metrics.update(source_object_clearance_m=source_gap, followup_object_clearance_m=follow_gap)
        if source_gap >= settings.robot_radius_m:
            return {**metrics, 'verdict': 'INAPPLICABLE', 'reason': 'the cylinder does not block the source path'}
        if follow_gap < settings.robot_radius_m:
            return {**metrics, 'verdict': 'VIOLATION', 'reason': 'the follow-up path still enters the object clearance'}
    return {**metrics, 'verdict': 'PASS', 'reason': ''}
