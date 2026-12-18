"""Where on the map is the robot? Scan-to-map fit and a grid search over planar poses (numpy only, no ROS).

The fit of a pose = the fraction of the scan's points that land within `radius` of an occupied map cell. On the lab map
(2026-11-05) a good pose scored 76-93 % at 10 cm; slam_toolbox's wrong start poses (robot on the start spot but turned
50-70 deg) scored 28-44 %. slam_toolbox in localisation mode does not recover from such a start, so initial_pose.py
searches x, y within a radius and all headings, and publishes the best pose on /initialpose.

Poses are (x, y, yaw) of the base in the map frame; scan points are (N, 2) in the base frame."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


def near_wall_mask(occupied: np.ndarray, resolution: float, radius: float) -> np.ndarray:
    """Cells within `radius` metres of an occupied cell (a disk dilation, no wrap-around at the edges)."""
    k = int(round(radius / resolution))
    h, w = occupied.shape
    padded = np.zeros((h + 2 * k, w + 2 * k), dtype=bool)
    padded[k:k + h, k:k + w] = occupied
    out = np.zeros_like(occupied, dtype=bool)
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if di * di + dj * dj <= k * k:
                out |= padded[k + di:k + di + h, k + dj:k + dj + w]
    return out


@dataclass
class GridMap:
    """An occupancy grid as nav_msgs/OccupancyGrid gives it: row 0 at origin_y, values 0..100, -1 unknown."""
    data: np.ndarray            # (height, width) int
    resolution: float
    origin_x: float
    origin_y: float

    def occupied(self, threshold: int = 65) -> np.ndarray:
        return self.data >= threshold


class FitScorer:
    """Fraction of scan points within `radius` of a wall, for one pose or a grid of poses at once."""

    def __init__(self, grid: GridMap, radius: float):
        self.mask = near_wall_mask(grid.occupied(), grid.resolution, radius)
        self.res, self.ox, self.oy = grid.resolution, grid.origin_x, grid.origin_y
        self.h, self.w = self.mask.shape

    def _hits(self, ix: np.ndarray, iy: np.ndarray) -> np.ndarray:
        inside = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        return inside & self.mask[np.clip(iy, 0, self.h - 1), np.clip(ix, 0, self.w - 1)]

    def score(self, points: np.ndarray, pose: tuple[float, float, float]) -> float:
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x = c * points[:, 0] - s * points[:, 1] + pose[0]
        y = s * points[:, 0] + c * points[:, 1] + pose[1]
        return float(self._hits(np.floor((x - self.ox) / self.res).astype(int),
                                np.floor((y - self.oy) / self.res).astype(int)).mean())

    def score_grid(self, points: np.ndarray, xs: np.ndarray, ys: np.ndarray, yaw: float) -> np.ndarray:
        """(len(ys), len(xs)) fits for every (x, y) at one heading."""
        c, s = math.cos(yaw), math.sin(yaw)
        rx = c * points[:, 0] - s * points[:, 1]
        ry = s * points[:, 0] + c * points[:, 1]
        ix = np.floor((rx[None, :] + xs[:, None] - self.ox) / self.res).astype(int)   # (X, N)
        iy = np.floor((ry[None, :] + ys[:, None] - self.oy) / self.res).astype(int)   # (Y, N)
        return self._hits(ix[None, :, :], iy[:, None, :]).mean(axis=2)


@dataclass
class Candidate:
    pose: tuple[float, float, float]
    fit: float          # at the fine radius (10 cm)
    coarse_fit: float   # at the coarse radius (25 cm)


def _angle_diff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def distinct(a: tuple[float, float, float], b: tuple[float, float, float], min_dist: float, min_angle: float) -> bool:
    return math.hypot(a[0] - b[0], a[1] - b[1]) > min_dist or _angle_diff(a[2], b[2]) > min_angle


def search(points: np.ndarray, center: tuple[float, float, float], fine: FitScorer, coarse: FitScorer,
           radius: float = 1.0, xy_step: float = 0.1, yaw_step: float = math.radians(3.0),
           yaw_range: float = math.pi, refine: int = 5) -> list[Candidate]:
    """Coarse grid (coarse scorer) over x, y within `radius` of `center` and yaw within `yaw_range` of its heading,
    then a finer grid (fine scorer) around the `refine` best coarse poses that are distinct from each other.
    Returns those refined candidates, best first."""
    offsets = np.arange(-radius, radius + 1e-9, xy_step)
    xs, ys = center[0] + offsets, center[1] + offsets
    n_yaw = max(1, int(round(2 * yaw_range / yaw_step)))
    yaws = center[2] + (np.arange(n_yaw) * yaw_step - yaw_range if yaw_range < math.pi else np.arange(n_yaw) * yaw_step)
    coarse_hits = []
    for yaw in yaws:
        g = coarse.score_grid(points, xs, ys, float(yaw))
        for flat in np.argsort(g, axis=None)[::-1][:refine]:
            j, i = np.unravel_index(flat, g.shape)
            coarse_hits.append((float(g[j, i]), (float(xs[i]), float(ys[j]), float(yaw))))
    coarse_hits.sort(key=lambda h: -h[0])
    seeds = []
    for _, pose in coarse_hits:
        if all(distinct(pose, s, 2 * xy_step, 2 * yaw_step) for s in seeds):
            seeds.append(pose)
        if len(seeds) == refine:
            break
    out = []
    fine_xy = np.arange(-xy_step, xy_step + 1e-9, xy_step / 4)
    for sx, sy, syaw in seeds:
        best = None
        for dyaw in np.arange(-yaw_step, yaw_step + 1e-9, yaw_step / 3):
            g = fine.score_grid(points, sx + fine_xy, sy + fine_xy, syaw + float(dyaw))
            j, i = np.unravel_index(int(np.argmax(g)), g.shape)
            if best is None or g[j, i] > best[0]:
                best = (float(g[j, i]), (sx + float(fine_xy[i]), sy + float(fine_xy[j]),
                                         float((syaw + dyaw + math.pi) % (2 * math.pi) - math.pi)))
        out.append(Candidate(best[1], best[0], coarse.score(points, best[1])))
    out.sort(key=lambda c: -c.fit)
    return out


def choose(candidates: list[Candidate], min_fit: float, margin: float, min_dist: float = 0.5,
           min_angle: float = math.radians(20)) -> tuple[Candidate | None, str]:
    """The best candidate if it fits well enough and no clearly different pose fits almost as well, else None; and why."""
    if not candidates:
        return None, 'no candidates'
    best = candidates[0]
    if not best.fit >= min_fit:   # not `<`: a NaN fit (a scan with no usable points) must be refused too, it passed before
        return None, f'best fit {best.fit:.0%} < {min_fit:.0%}'
    rivals = [c for c in candidates[1:] if distinct(c.pose, best.pose, min_dist, min_angle)]
    if rivals and rivals[0].fit > best.fit - margin:
        r = rivals[0]
        return None, (f'ambiguous: ({best.pose[0]:.2f}, {best.pose[1]:.2f}, {math.degrees(best.pose[2]):.0f} deg) '
                      f'{best.fit:.0%} vs ({r.pose[0]:.2f}, {r.pose[1]:.2f}, {math.degrees(r.pose[2]):.0f} deg) '
                      f'{r.fit:.0%}')
    return best, 'ok'
