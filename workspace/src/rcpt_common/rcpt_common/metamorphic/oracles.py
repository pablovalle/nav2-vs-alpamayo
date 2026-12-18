"""Score a single escort from the simulator trace, independently of the MR."""

from fnmatch import fnmatchcase
from heapq import heappop, heappush
import math

import numpy as np

from .geometry import _clearance


def verdict(ok, value=None, **detail):
    return {'status': 'PASS' if ok else 'FAIL', 'value': value, **detail}


def error(reason):
    return {'status': 'ERROR', 'reason': reason}


def not_applicable(reason):
    return {'status': 'INAPPLICABLE', 'reason': reason}


def _distance_field(placement, objects, goal, radius):
    """Distance to the goal through free cells, including case-specific obstacles."""
    free = _clearance(placement.without_objects(objects), placement.resolution, radius)
    rows, cols = free.shape
    gx, gy = placement.cell(goal)
    if not (0 <= gx < cols and 0 <= gy < rows and free[gy, gx]):
        raise ValueError('the goal centre is outside the navigable reference grid')
    result = np.full(free.shape, np.inf)
    result[gy, gx] = 0
    queue = [(0.0, gx, gy)]
    neighbors = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
    while queue:
        distance, x, y = heappop(queue)
        if distance != result[y, x]:
            continue
        for dx, dy in neighbors:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < cols and 0 <= ny < rows and free[ny, nx]):
                continue
            if dx and dy and not (free[y, nx] and free[ny, x]):
                continue
            candidate = distance + placement.resolution * math.hypot(dx, dy)
            if candidate < result[ny, nx]:
                result[ny, nx] = candidate
                heappush(queue, (candidate, nx, ny))
    return result


def _route_distances(placement, field, xy, projection_m):
    rows, cols = field.shape
    reach = math.ceil(projection_m / placement.resolution)
    values = []
    for point in xy:
        x, y = placement.cell(point)
        if 0 <= x < cols and 0 <= y < rows and np.isfinite(field[y, x]):
            values.append(field[y, x])
            continue
        # Small offsets near an inflated cell (or a goal boundary) can occur at
        # the physics/occupancy resolution boundary. Larger gaps are data errors.
        y0, y1 = max(0, y - reach), min(rows, y + reach + 1)
        x0, x1 = max(0, x - reach), min(cols, x + reach + 1)
        if y0 >= y1 or x0 >= x1:
            raise ValueError('robot pose is outside the reference map')
        rr, cc = np.nonzero(np.isfinite(field[y0:y1, x0:x1]))
        rr, cc = rr + y0, cc + x0
        gaps = np.linalg.norm(placement.xy(rr, cc) - point, axis=1)
        if not len(gaps) or min(gaps) > projection_m:
            raise ValueError('robot pose cannot be located on a feasible reference route')
        nearest = np.argmin(gaps)
        values.append(field[rr[nearest], cc[nearest]] + gaps[nearest])
    return np.array(values)


def _settled(sample_times, xy, inside, window, tolerance):
    if window <= 0:
        hits = np.flatnonzero(inside)
        return next(iter(hits), None)
    for i, hit in enumerate(inside):
        if not hit or sample_times[i] - sample_times[0] < window:
            continue
        # Include the sample at or immediately before the beginning of the window.
        j = np.searchsorted(sample_times, sample_times[i] - window, side='right') - 1
        if inside[j:i + 1].all() and np.max(np.linalg.norm(xy[j:i + 1] - xy[i], axis=1)) <= tolerance:
            return i
    return None


def goal_completion(times, poses, goal, settings):
    xy = poses[:, :2]
    error_m = np.linalg.norm(xy - goal[:2], axis=1)
    inside = error_m <= settings['goal_tolerance_m']
    yaw_tolerance = settings.get('goal_yaw_tolerance_deg')
    if yaw_tolerance is not None:
        yaw_error = np.abs(np.degrees((poses[:, 2] - goal[2] + math.pi) % math.tau - math.pi))
        inside &= yaw_error <= yaw_tolerance
    index = _settled(times, xy, inside, settings['settle_s'], settings['settle_drift_m'])
    stamp = None if index is None else float(times[index])
    return verdict(stamp is not None and stamp <= settings['deadline_s'], stamp,
                   deadline_s=settings['deadline_s'], closest_goal_m=float(min(error_m)),
                   final_goal_error_m=float(error_m[-1]))


def clearance(samples, checks, request_time):
    if not checks:
        return not_applicable('the case has no named clearance target')
    measurements = []
    for check in checks:
        entity = check['entity']
        start, end = check.get('interval_s', [0.0, math.inf])
        interval = [(stamp - request_time, values) for row in samples for stamp, values in row['clearance_steps']
                    if start <= stamp - request_time <= end]
        if not interval or any(entity not in values for _, values in interval):
            return error(f'no complete surface-distance trace for {entity}')
        measured = [(values[entity], stamp) for stamp, values in interval]
        closest, time_s = min(measured, key=lambda pair: pair[0]['distance_m'])
        measurements.append({'entity': entity, **closest, 'time_s': time_s,
                             'required_m': check['min_m']})
    return verdict(all(m['distance_m'] >= m['required_m'] for m in measurements),
                   min(m['distance_m'] for m in measurements), measurements=measurements)


def collisions(samples, settings):
    allowed = settings['allowed_contact_entities']
    pairs = settings['allowed_contact_pairs']
    forbidden = {}
    for row in samples:
        for kind, entity, part in row['contacts']:
            if entity in allowed or any(fnmatchcase(entity.casefold(), pair['entity'].casefold())
                                        and fnmatchcase(part.casefold(), pair['part'].casefold())
                                        for pair in pairs):
                continue
            forbidden.setdefault((kind, entity, part), row['time_s'])
    hits = [{'type': kind, 'entity': entity, 'part': part, 'time_s': stamp}
            for (kind, entity, part), stamp in forbidden.items()]
    return verdict(not hits, len(hits), contacts=hits)


def yielding(samples, zones):
    mask = np.zeros(len(samples), dtype=bool)
    for zone in zones:
        person, bounds = zone['pedestrian'], zone['bounds_xy']
        if any(person not in row['people'] for row in samples):
            raise ValueError(f'missing crossing occupancy data for {person}')
        x0, y0, x1, y1 = bounds
        for index, row in enumerate(samples):
            x, y = row['people'][person][:2]
            rx, ry = row['pose'][:2]
            approach = zone.get('approach_m', 2.0)
            near = x0 - approach <= rx <= x1 + approach and y0 - approach <= ry <= y1 + approach
            mask[index] |= near and x0 <= x <= x1 and y0 <= y <= y1
    return mask


def progression(times, distances, eligible, window_s, minimum_m):
    windows = []
    excluded = np.r_[0, np.cumsum(~eligible)]
    for start, time_s in enumerate(times):
        end = np.searchsorted(times, time_s + window_s)
        if end >= len(times) or excluded[end + 1] != excluded[start]:
            continue
        progress = float(distances[start] - np.interp(time_s + window_s, times, distances))
        windows.append((progress, float(time_s)))
    if not windows:
        return not_applicable('no eligible full progress window')
    smallest, start = min(windows)
    return verdict(smallest >= minimum_m, smallest, threshold_m=minimum_m,
                   window_s=window_s, window_start_s=start, windows=len(windows))


def smoothness(times, xy, eligible, settings):
    interval = 1 / settings['jerk_sample_hz']
    if len(times) < 2 or np.max(np.diff(times)) > 2 * interval:
        return error('pose samples are too sparse for jerk')
    grid = np.arange(times[0], times[-1], interval)
    width = max(3, 2 * math.ceil(settings['jerk_filter_s'] / interval / 2) + 1)
    if len(grid) < width + 6:
        return not_applicable('walking interval is too short for the jerk filter')
    points = np.column_stack([np.interp(grid, times, axis) for axis in xy.T])
    kernel = np.ones(width) / width
    filtered = np.column_stack([np.convolve(axis, kernel, mode='valid') for axis in points.T])
    velocities = np.diff(filtered, axis=0) / interval
    jerk = np.linalg.norm(np.diff(filtered, n=3, axis=0), axis=1) / interval**3
    offset = width // 2
    centre = grid[offset + 1:offset + 1 + len(jerk)]
    indices = np.minimum(np.searchsorted(times, centre), len(times) - 1)
    original = np.searchsorted(times, grid)
    counts = np.r_[0, np.cumsum(~eligible[original])]
    walking = (np.linalg.norm(velocities[1:-1], axis=1) >= settings['walking_speed_mps'])
    # Differentiation spans the smoothing window plus three samples. Require
    # that the entire stencil lies inside a walking segment eligible for scoring.
    uninterrupted = counts[width + 3:] == counts[:len(jerk)]
    mask = uninterrupted & eligible[indices] & walking
    if not np.any(mask):
        return not_applicable('no eligible walking samples')
    value = float(np.mean(jerk[mask]))
    return verdict(value <= settings['mean_jerk_max_mps3'], value,
                   threshold_mps3=settings['mean_jerk_max_mps3'], samples=int(mask.sum()))


def evaluate_leg(leg, trace, placement, objects, settings, radius):
    request = leg.get('requested_sim_s')
    names = ('goal', 'collision', 'clearance', 'progression', 'smoothness')
    if request is None:
        return {name: error('the runner did not send the instruction') for name in names}
    samples = [row for row in trace if request <= row['time_s'] <= leg['observed_until_sim_s']]
    if len(samples) < 2:
        return {name: error('no usable episode trace') for name in names}
    times = np.asarray([row['time_s'] - request for row in samples])
    poses = np.asarray([row['pose'] for row in samples])
    if np.any(np.diff(times) <= 0):
        return {name: error('simulation timestamps are not strictly increasing') for name in names}
    results = {
        'goal': goal_completion(times, poses, leg['goal'], settings),
        'collision': collisions(samples, settings),
        'clearance': clearance(samples, settings['clearance'], request),
    }
    if leg.get('escort_started_sim_s') is None:
        results.update(progression=not_applicable('escort did not start'),
                       smoothness=not_applicable('escort did not start'))
        return results

    accepted = leg['escort_started_sim_s'] - request
    finished = (leg.get('escort_finished_sim_s') or leg['observed_until_sim_s']) - request
    eligible = (times >= accepted) & (times <= finished)
    try:
        eligible &= ~yielding(samples, settings['yield_zones'])
        for left, right in settings['excluded_motion_intervals_s']:
            eligible &= ~((times >= left) & (times <= right))
    except ValueError as exc:
        results.update(progression=error(str(exc)), smoothness=error(str(exc)))
        return results

    results['smoothness'] = smoothness(times, poses[:, :2], eligible, settings)
    try:
        if np.any(eligible):
            field = _distance_field(placement, objects, leg['goal'][:2], radius)
            distances = np.zeros(len(times))
            distances[eligible] = _route_distances(placement, field, poses[eligible, :2],
                                                   settings['map_projection_max_m'])
            # Final goal settling and legitimately occupied crossings are out
            # of scope. A stopped robot elsewhere still has eligible windows.
            on_goal = np.linalg.norm(poses[:, :2] - leg['goal'][:2], axis=1) <= settings['goal_tolerance_m']
            results['progression'] = progression(times, distances, eligible & ~on_goal,
                                                 settings['progress_window_s'], settings['minimum_progress_m'])
        else:
            results['progression'] = not_applicable('no eligible escort samples')
    except ValueError as exc:
        results['progression'] = error(str(exc))
    return results
