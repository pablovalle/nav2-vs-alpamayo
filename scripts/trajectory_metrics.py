"""Metrics for sampled planar escort trajectories and case OBBs."""

import csv
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter

TRAJECTORY_FIELDS = ("sim_time_s", "x_m", "y_m", "yaw_rad")
FIELDS = (
    "path_length_m", "spl", "progress_ratio", "mean_speed_mps",
    "min_object_dist_m", "closest_object_id", "min_object_dist_sim_s", "near_miss_steps",
    "rms_linear_acc_mps2", "rms_planar_jerk_mps3", "p95_planar_jerk_mps3",
    "max_planar_jerk_mps3", "rms_angular_vel_rps", "rms_angular_acc_rps2",
    "heading_oscillation_rad", "stuck_time_s", "stuck_ratio",
)


def _distance(local, half_extents):
    return np.linalg.norm(np.maximum(np.abs(local) - half_extents, 0), axis=-1)


def _closest_on_path(times, local, half_extents):
    """Minimum distance between the closed rectangle and the piecewise-linear path."""
    if len(times) == 1:
        return float(_distance(local, half_extents)[0]), float(times[0])
    start, delta = local[:-1], np.diff(local, axis=0)
    candidates = [np.zeros(len(delta)), np.ones(len(delta))]
    # A minimum lies at a segment endpoint, an edge crossing, or the projection
    # onto a corner. A segment parallel to an edge has an equally close endpoint or crossing.
    for axis, half in enumerate(half_extents):
        for edge in (-half, half):
            candidates.append(np.divide(edge - start[:, axis], delta[:, axis],
                                        out=np.zeros(len(delta)), where=delta[:, axis] != 0))
    squared = np.sum(delta ** 2, axis=1)
    for x in (-half_extents[0], half_extents[0]):
        for y in (-half_extents[1], half_extents[1]):
            candidates.append(np.divide(np.sum(((x, y) - start) * delta, axis=1), squared,
                                        out=np.zeros(len(delta)), where=squared > 0))
    fractions = np.clip(np.column_stack(candidates), 0, 1)
    distances = _distance(start[:, None, :] + fractions[..., None] * delta[:, None, :], half_extents)
    minimum = float(distances.min())
    instants = times[:-1, None] + fractions * np.diff(times)[:, None]
    return minimum, float(instants[distances == minimum].min())


def _object_metrics(times, points, sampled, objects, radius):
    if not objects:
        return {"near_miss_steps": 0}
    closest = []
    near = np.zeros(len(sampled), dtype=bool)
    for obj in objects:
        yaw = np.deg2rad(obj.get("yaw_deg", 0))
        c, s = np.cos(yaw), np.sin(yaw)
        inverse = np.array(((c, -s), (s, c)))
        center = np.array((obj["x_m"], obj["y_m"]))
        half = np.array((obj["width_m"], obj["depth_m"])) / 2
        distance, instant = _closest_on_path(times, (points - center) @ inverse, half)
        closest.append((distance - radius, instant, obj["id"]))
        near |= _distance((sampled - center) @ inverse, half) - radius < 0.15
    distance, instant, identifier = min(closest)
    return dict(min_object_dist_m=distance, min_object_dist_sim_s=instant,
                closest_object_id=identifier, near_miss_steps=int(near.sum()))


def _rms(samples):
    return float(np.sqrt(np.mean(np.asarray(samples) ** 2)))


def _dynamics(samples, dt, duration):
    if len(samples) < 2:
        return {}
    if len(samples) >= 5:
        samples = savgol_filter(samples, 5, 2, axis=0)
    velocity = np.gradient(samples, dt, axis=0, edge_order=2 if len(samples) >= 3 else 1)
    planar_speed = np.linalg.norm(velocity[:, :2], axis=1)
    angular_velocity = velocity[:, 2]
    stopped = (planar_speed[:-1] + planar_speed[1:]) / 2 < 0.05
    stuck_time = float(stopped.sum() * dt)
    result = dict(rms_angular_vel_rps=_rms(angular_velocity),
                  heading_oscillation_rad=float(np.abs(np.diff(samples[:, 2])).sum()),
                  stuck_time_s=stuck_time, stuck_ratio=100 * stuck_time / duration)
    if len(samples) >= 3:
        acceleration = np.gradient(velocity, dt, axis=0, edge_order=2)
        result.update(rms_linear_acc_mps2=_rms(np.linalg.norm(acceleration[:, :2], axis=1)),
                      rms_angular_acc_rps2=_rms(acceleration[:, 2]))
        if len(samples) >= 4:
            jerk = np.linalg.norm(np.gradient(acceleration[:, :2], dt, axis=0, edge_order=2), axis=1)
            result.update(rms_planar_jerk_mps3=_rms(jerk), p95_planar_jerk_mps3=float(np.percentile(jerk, 95)),
                          max_planar_jerk_mps3=float(jerk.max()))
    return result


def compute(path: Path, *, start, goal, estimated_route_m, succeeded, robot_radius_m, objects, dt=0.1):
    """Compute metrics. Blank fields represent unavailable observations."""
    if not np.isfinite(dt) or dt <= 0 or estimated_route_m <= 0 or robot_radius_m < 0:
        raise ValueError("trajectory metrics require positive dt and route length and a nonnegative radius")
    result = dict.fromkeys(FIELDS)
    if not succeeded:
        result["spl"] = 0.0
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != TRAJECTORY_FIELDS:
            raise ValueError(f"{path}: invalid trajectory columns")
        entries = {}
        for row in reader:
            try:
                instant, *pose = (float(row[key]) for key in TRAJECTORY_FIELDS)
            except (TypeError, ValueError):
                if None in row.values() and stream.readline() == "":
                    break  # interrupted write at the last sample
                raise ValueError(f"{path}: invalid trajectory sample at row {reader.line_num}") from None
            if not np.isfinite((instant, *pose)).all():
                raise ValueError(f"{path}: nonfinite trajectory sample at row {reader.line_num}")
            entries[instant] = pose
    if not entries:
        return result

    times = np.array(sorted(entries))
    poses = np.array([entries[instant] for instant in times])
    length = float(np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1).sum())
    duration = float(times[-1] - times[0])
    direct = float(np.linalg.norm(np.asarray(goal) - start))
    remaining = float(np.linalg.norm(np.asarray(goal) - poses[-1, :2]))
    result.update(path_length_m=length, mean_speed_mps=length / duration if duration else None,
                  progress_ratio=float(np.clip(1 - remaining / direct, 0, 1)) if direct else None,
                  spl=estimated_route_m / max(estimated_route_m, length) if succeeded else 0.0)

    uniform = times[0] + np.arange(int(np.floor(duration / dt + 1e-8)) + 1) * dt
    uniform = uniform[uniform <= times[-1] + 1e-9]
    samples = np.column_stack([np.interp(uniform, times, column) for column in
                               (poses[:, 0], poses[:, 1], np.unwrap(poses[:, 2]))])
    result.update(_object_metrics(times, poses[:, :2], samples[:, :2], objects, robot_radius_m))
    result.update(_dynamics(samples, dt, duration))
    return result
