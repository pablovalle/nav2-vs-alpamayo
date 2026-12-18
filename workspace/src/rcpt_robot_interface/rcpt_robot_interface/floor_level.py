"""The LiDAR mount's tilt and height from the floor in its own cloud (numpy only, no ROS).

base_footprint is the floor, so the floor plane, not the IMU's gravity, is what levels the cloud for /scan (on the G1
gravity read ~2 deg more pitch, and the tilt changes by ~+-1 deg each time the robot stands up: 2026-11-16, 4 runs).
Used by lio_odom at start-up (auto_level) and by eval/g1/calibrate_mount.py."""
from __future__ import annotations

import math

import numpy as np

from .lio_odom_math import rpy_to_matrix


def tilt_from_up(up):
    """(roll, pitch) such that rpy_to_matrix(roll, pitch, 0) @ up points straight up (+z): `up` is gravity's reaction
    (an accelerometer at rest) or a floor normal, in the sensor frame."""
    ax, ay, az = up
    return math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))


def floor_plane(points_level, min_r=0.8, max_r=15.0, cell=0.25, tol=0.04, max_tilt_deg=10.0, min_depth=0.2, seed=0):
    """Floor in an already roughly levelled cloud. Walls outnumber floor returns, so: the lowest point of each
    cell x cell column below the sensor (columns that only see the ceiling would otherwise win), then RANSAC for
    the near-horizontal plane with the most of those, then least squares.
    Returns (unit normal pointing up, height of the origin above the plane, inlier columns)."""
    r = np.hypot(points_level[:, 0], points_level[:, 1])
    p = points_level[(r > min_r) & (r < max_r) & (points_level[:, 2] < -min_depth)]
    if len(p) < 3:
        raise ValueError('no floor plane found')
    keys = np.floor(p[:, :2] / cell).astype(np.int64)
    order = np.lexsort((p[:, 2], keys[:, 1], keys[:, 0]))
    first = np.r_[True, np.any(np.diff(keys[order], axis=0) != 0, axis=1)]
    low = p[order[first]]                                         # lowest point per column
    if len(low) < 30:
        raise ValueError('no floor plane found')
    rng = np.random.default_rng(seed)
    best, cos_max = None, math.cos(math.radians(max_tilt_deg))
    for _ in range(1000):
        a, b, c = low[rng.choice(len(low), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9 or abs(n[2]) / norm < cos_max:
            continue
        n = n / norm
        inl = np.abs((low - a) @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 30:
        raise ValueError('no floor plane found')
    inl = low[best]
    centroid = inl.mean(axis=0)
    n = np.linalg.svd(inl - centroid)[2][2]
    n = n if n[2] > 0 else -n
    return n, float(-(centroid @ n)), int(best.sum())


def level_mount(points, mount, max_dev_deg=4.0, max_dz_m=0.15):
    """The mount [x, y, z, roll, pitch, yaw] with z, roll and pitch re-measured on the floor in `points` (Nx3, the
    sensor frame of the mount); x, y and yaw are kept (the floor cannot tell them). The configured mount levels the
    cloud first, so the floor search starts near level. Returns (new mount, info). Raises ValueError when no floor is
    found or the result is more than max_dev_deg / max_dz_m from the configured mount (then keep that one)."""
    x, y, z, roll, pitch, yaw = (float(v) for v in mount)
    r0 = rpy_to_matrix(roll, pitch, 0.0)
    pts = np.asarray(points, dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    n, height, inliers = floor_plane(pts @ r0.T)
    dev = math.degrees(math.acos(min(1.0, float(n[2]))))
    new_roll, new_pitch = tilt_from_up(r0.T @ n)
    info = {'tilt_change_deg': dev, 'height_m': height, 'floor_columns': inliers,
            'roll_deg': math.degrees(new_roll), 'pitch_deg': math.degrees(new_pitch)}
    if dev > max_dev_deg or abs(height - z) > max_dz_m:
        raise ValueError(f'floor {dev:.1f} deg / {height - z:+.2f} m from the configured mount: not the floor? '
                         f'({info})')
    return [x, y, height, new_roll, new_pitch, yaw], info
