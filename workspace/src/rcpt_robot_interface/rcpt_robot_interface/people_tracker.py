"""Moving things the saved map does not have (people), from /scan: pure logic, no ROS.

1. The scan's returns in the map frame, minus those within `static_margin_m` of an occupied map cell (walls, fixed
   furniture). Localisation is good to ~5-10 cm on the robot (slam_toolbox p95 6.5 cm), hence ~0.2 m.
2. Clusters in scan order: consecutive returns closer than `gap_m` belong together (a person in the 0.25-1.4 m band is
   one 0.3-0.6 m blob of torso and arms). Clusters wider than `max_width_m` are walls the map lacks, not people.
3. Tracks: a constant-velocity Kalman filter per cluster (state x, y, vx, vy in the map frame, so the robot's own motion
   cancels out), nearest-neighbour association within `gate_m`. A track is confirmed after `confirm_hits` hits and
   dropped after `forget_s` unseen. It is `moving` once faster than `moving_mps` for `moving_s`, and stops being so
   after `still_s` slower than `still_mps` (hysteresis: the MID-360 band flickers on partly seen bodies).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np


@dataclass(frozen=True)
class TrackerParams:
    static_margin_m: float = 0.2
    gap_m: float = 0.35
    min_points: int = 3
    max_width_m: float = 1.2
    gate_m: float = 0.8
    confirm_hits: int = 3
    forget_s: float = 1.5            # a person half hidden for a moment keeps their track (a new id = a new wait)
    accel_std: float = 1.5           # process noise: how fast a person can change velocity, m/s^2
    measure_std_m: float = 0.08      # cluster centre noise
    moving_mps: float = 0.3
    moving_s: float = 0.5
    still_mps: float = 0.2
    still_s: float = 1.5


class StaticMap:
    """Occupancy grid (nav_msgs/OccupancyGrid layout: row-major, row 0 at the origin's y) grown by a margin."""

    def __init__(self, data, width: int, height: int, resolution: float, origin_xy: tuple[float, float],
                 margin_m: float, occupied: int = 65):
        grid = np.asarray(data, dtype=np.int16).reshape(height, width) >= occupied
        r = int(math.ceil(margin_m / resolution))
        grown = grid.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy > r * r or (dx == 0 and dy == 0):
                    continue
                shifted = np.zeros_like(grid)
                ys = slice(max(dy, 0), height + min(dy, 0))
                xs = slice(max(dx, 0), width + min(dx, 0))
                yo = slice(max(-dy, 0), height + min(-dy, 0))
                xo = slice(max(-dx, 0), width + min(-dx, 0))
                shifted[ys, xs] = grid[yo, xo]
                grown |= shifted
        self.near = grown
        self.resolution = resolution
        self.origin = origin_xy

    def is_static(self, xy: np.ndarray) -> np.ndarray:
        """True where a point (N x 2, map frame) is within the margin of the map's walls, or off the map."""
        cols = np.floor((xy[:, 0] - self.origin[0]) / self.resolution).astype(int)
        rows = np.floor((xy[:, 1] - self.origin[1]) / self.resolution).astype(int)
        h, w = self.near.shape
        inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        out = np.ones(len(xy), bool)
        out[inside] = self.near[rows[inside], cols[inside]]
        return out


def scan_points(ranges, angle_min: float, angle_increment: float, pose: tuple[float, float, float]) -> np.ndarray:
    """Finite returns of a scan taken at `pose` (x, y, yaw of the scan frame in the map) -> N x 2 map points, in beam
    order (inf/nan dropped)."""
    r = np.asarray(ranges, dtype=float)
    ok = np.isfinite(r)
    angles = angle_min + np.arange(len(r)) * angle_increment + pose[2]
    return np.stack([pose[0] + r[ok] * np.cos(angles[ok]), pose[1] + r[ok] * np.sin(angles[ok])], axis=1)


def clusters(points: np.ndarray, p: TrackerParams, wrap: bool = True) -> list[tuple[np.ndarray, float]]:
    """Scan-ordered points -> [(centre, width)] of runs whose consecutive points are within gap_m (`wrap`: the last
    point continues into the first, as in a full 360 deg scan)."""
    n = len(points)
    if n == 0:
        return []
    if not wrap:
        cut = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > p.gap_m) + 1
        return _measure(np.split(np.arange(n), cut), points, p)
    jumps = np.linalg.norm(np.diff(points, axis=0, append=points[:1]), axis=1) > p.gap_m   # jump after point i
    if not jumps.any():
        groups = [np.arange(n)]
    else:
        start = (int(np.flatnonzero(jumps)[-1]) + 1) % n    # begin right after a jump so a run never wraps mid-group
        order = np.roll(np.arange(n), -start)
        cut = np.flatnonzero(jumps[order]) + 1
        groups = np.split(order, cut[cut < n])
    return _measure(groups, points, p)


def _measure(groups, points, p: TrackerParams) -> list[tuple[np.ndarray, float]]:
    out = []
    for g in groups:
        if len(g) < p.min_points:
            continue
        pts = points[g]
        width = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))
        if width <= p.max_width_m:
            out.append((pts.mean(axis=0), width))
    return out


@dataclass
class Track:
    id: int
    x: np.ndarray                      # [x, y, vx, vy]
    P: np.ndarray
    last_seen: float
    hits: int = 1
    moving: bool = False
    _fast_since: float | None = None
    _slow_since: float | None = None

    @property
    def position(self) -> tuple[float, float]:
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity(self) -> tuple[float, float]:
        return float(self.x[2]), float(self.x[3])

    @property
    def speed(self) -> float:
        return math.hypot(self.x[2], self.x[3])


@dataclass
class Tracker:
    p: TrackerParams = field(default_factory=TrackerParams)
    tracks: list[Track] = field(default_factory=list)
    _next_id: int = 1
    _time: float | None = None

    def _predict(self, t: float) -> None:
        if self._time is None:
            self._time = t
            return
        dt = max(0.0, t - self._time)
        self._time = t
        if dt == 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.p.accel_std ** 2
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        Q = G @ G.T * q
        for tr in self.tracks:
            tr.x = F @ tr.x
            tr.P = F @ tr.P @ F.T + Q

    def update(self, t: float, centres: list[np.ndarray]) -> list[Track]:
        """One scan's cluster centres (map frame) at time t -> the confirmed tracks."""
        p = self.p
        self._predict(t)
        H = np.array([[1.0, 0, 0, 0], [0, 1.0, 0, 0]])
        R = np.eye(2) * p.measure_std_m ** 2
        free = list(range(len(centres)))
        # Greedy nearest-neighbour: closest (track, cluster) pairs first.
        pairs = sorted((float(np.linalg.norm(tr.x[:2] - c)), i, j)
                       for i, tr in enumerate(self.tracks) for j, c in enumerate(centres))
        used_tracks = set()
        for d, i, j in pairs:
            if d > p.gate_m or i in used_tracks or j not in free:
                continue
            tr = self.tracks[i]
            S = H @ tr.P @ H.T + R
            K = tr.P @ H.T @ np.linalg.inv(S)
            tr.x = tr.x + K @ (centres[j] - H @ tr.x)
            tr.P = (np.eye(4) - K @ H) @ tr.P
            tr.last_seen, tr.hits = t, tr.hits + 1
            used_tracks.add(i)
            free.remove(j)
        for j in free:
            P0 = np.diag([p.measure_std_m ** 2, p.measure_std_m ** 2, 1.0, 1.0])
            self.tracks.append(Track(self._next_id, np.array([*centres[j], 0.0, 0.0]), P0, t))
            self._next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr.last_seen <= p.forget_s]
        for tr in self.tracks:
            self._classify(tr, t)
        return self.confirmed()

    def _classify(self, tr: Track, t: float) -> None:
        p = self.p
        speed = tr.speed
        tr._fast_since = (tr._fast_since or t) if speed > p.moving_mps else None
        tr._slow_since = (tr._slow_since or t) if speed < p.still_mps else None
        if not tr.moving and tr._fast_since is not None and t - tr._fast_since >= p.moving_s:
            tr.moving = True
        elif tr.moving and tr._slow_since is not None and t - tr._slow_since >= p.still_s:
            tr.moving = False

    def confirmed(self) -> list[Track]:
        return [tr for tr in self.tracks if tr.hits >= self.p.confirm_hits]


def people_from_scan(tracker: Tracker, static: StaticMap | None, t: float, ranges, angle_min: float,
                     angle_increment: float, pose: tuple[float, float, float]) -> list[Track]:
    """The whole chain for one scan."""
    pts = scan_points(ranges, angle_min, angle_increment, pose)
    if static is not None and len(pts):
        # Keep the beam order: drop static points but cut the run there (a wall point between two people splits them).
        keep = ~static.is_static(pts)
        runs, current = [], []
        for point, k in zip(pts, keep):
            if k:
                current.append(point)
            elif current:
                runs.append(np.array(current))
                current = []
        if current:
            runs.append(np.array(current))
        # A run that is the whole scan wraps around; runs cut by static points do not.
        whole = len(runs) == 1 and keep.all()
        found = [c for run in runs for c in clusters(run, tracker.p, wrap=whole)]
    else:
        found = clusters(pts, tracker.p)
    return tracker.update(t, [c for c, _ in found])
