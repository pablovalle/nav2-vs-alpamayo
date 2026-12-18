"""Pure logic for the route log: a planned path (list of map-frame (x, y)) -> a short JSON-able record.
nav2_escort writes one JSON line per plan Nav2's planner publishes (`plan`), so a failed escort can be replayed on the map."""
from __future__ import annotations

import math


def path_length(points: list[tuple[float, float]]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def downsample(points: list[tuple[float, float]], step_m: float = 0.5) -> list[tuple[float, float]]:
    """Every point at least `step_m` (path distance) after the last kept one, plus the first and last."""
    if len(points) <= 2:
        return list(points)
    out, acc = [points[0]], 0.0
    for a, b in zip(points, points[1:]):
        acc += math.dist(a, b)
        if acc >= step_m:
            out.append(b)
            acc = 0.0
    if out[-1] != points[-1]:
        out.append(points[-1])
    return out


def rounded_pose(pose):
    return None if pose is None else [round(v, 3) for v in pose]


def plan_record(t: float, place: str, pose, fit, points: list[tuple[float, float]], step_m: float = 0.5,
                odom=None) -> dict:
    """One log line: time, escort destination, the robot's pose (x, y, yaw) in the map and in the odometry frame and the
    scan fit when the plan arrived, the path. map pose vs odom pose = the localisation's correction of the odometry:
    if it grows while the fit falls, the odometry drifted and localisation stopped correcting it."""
    return {'t': round(t, 3), 'event': 'plan', 'place': place, 'pose': rounded_pose(pose), 'odom': rounded_pose(odom),
            'fit': None if fit is None else round(float(fit), 3),
            'length_m': round(path_length(points), 2),
            'path': [[round(x, 2), round(y, 2)] for x, y in downsample(points, step_m)]}
