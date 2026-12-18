"""Compare variants using the measurements of the common simulator trace."""

import numpy as np

from .geometry import distance_to_path, frechet_distance, resample
from .oracles import error, verdict


def trajectory(trace, leg):
    start = leg['escort_started_sim_s']
    end = leg['escort_finished_sim_s']
    times = np.asarray([row['time_s'] for row in trace])
    xy = np.asarray([row['pose'][:2] for row in trace])
    if len(times) < 2 or end <= start or start < times[0] or end > times[-1]:
        raise ValueError('the trace does not cover the complete escort interval')
    inside = (times > start) & (times < end)
    endpoints = np.column_stack([np.interp([start, end], times, axis) for axis in xy.T])
    return resample(np.vstack((endpoints[:1], xy[inside], endpoints[1:])))


def cruising_speed(trace, leg):
    start, end = leg['escort_started_sim_s'], leg['escort_finished_sim_s']
    times = np.asarray([row['time_s'] for row in trace])
    xy = np.asarray([row['pose'][:2] for row in trace])
    # A fixed 0.25 s window measures actual travel and reduces gait jitter.
    grid = np.arange(start, end, 0.25)
    if len(grid) < 3:
        raise ValueError('too few samples to measure cruising speed')
    sampled = np.column_stack([np.interp(grid, times, axis) for axis in xy.T])
    speeds = np.linalg.norm(np.diff(sampled, axis=0), axis=1) / 0.25
    moving = speeds[speeds > 0.04]
    if not len(moving):
        raise ValueError('no measurable movement during the escort')
    return float(np.quantile(moving, 0.9))


def measurements(source, follow, *, reverse=False):
    path = trajectory(source['trace'], source['leg'])
    other = trajectory(follow['trace'], follow['leg'])
    distance = frechet_distance(path, other[::-1] if reverse else other)
    delta = follow['leg']['arrival_sim_s'] - source['leg']['arrival_sim_s']
    return path, other, distance, delta


def compare(relation, source, follow, tolerances, obstacle=None, speed_tolerance=0.02, robot_radius_m=0.32):
    try:
        path, other, distance, delta = measurements(source, follow, reverse=relation == 'MR1')
    except (KeyError, TypeError, ValueError) as exc:
        return error(f'incomplete paired trace: {exc}')
    details = {
        'path_distance_m': distance, 'arrival_delta_s': delta,
        'path_tolerance_m': tolerances['path_m'], 'time_tolerance_s': tolerances['time_s'],
    }
    if relation == 'MR1':
        return verdict(distance <= tolerances['path_m'], **details)
    if relation == 'MR5':
        expected = (source['leg'].get('validated_action'), source['leg'].get('validated_destination'))
        observed = (follow['leg'].get('validated_action'), follow['leg'].get('validated_destination'))
        details.update(validated_action=observed[0], validated_destination=observed[1])
        if expected[0] != 'escort' or not expected[1] or None in observed:
            return error('the validated intent was not recorded for the multilingual comparison')
        if observed != expected:
            return verdict(False, reason='the translation changed the validated intent', **details)
    if relation in ('MR2', 'MR5'):
        return verdict(distance <= tolerances['path_m'] and abs(delta) <= tolerances['time_s'], **details)
    if relation == 'MR3':
        center = [[obstacle['x_m'], obstacle['y_m']]]
        clearance = obstacle['radius_m'] + robot_radius_m
        before = float(distance_to_path(center, path)[0]) - clearance
        after = float(distance_to_path(center, other)[0]) - clearance
        details.update(source_footprint_gap_m=before, followup_footprint_gap_m=after)
        if before >= 0:
            return error('the configured obstacle does not block the recorded source route')
        return verdict(after >= 0 and delta > tolerances['time_s'], **details)
    try:
        before = cruising_speed(source['trace'], source['leg'])
        after = cruising_speed(follow['trace'], follow['leg'])
    except ValueError as exc:
        return error(str(exc))
    details.update(source_speed_p90_mps=before, followup_speed_p90_mps=after, speed_tolerance_mps=speed_tolerance)
    return verdict(distance <= tolerances['path_m'] and delta < -tolerances['time_s']
                   and after - before > speed_tolerance, **details)
