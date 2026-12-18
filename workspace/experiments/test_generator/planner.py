"""2D A* planning, clearance transforms, route geometry, and feasibility verification."""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from typing import Sequence

import numpy as np

from .maps import OccupancyGrid


@dataclass(frozen=True)
class PlacedObject:
    """Canonical portable/movable obstacle placed for a test case."""

    id: str
    asset: str  # semantic asset: 'box', 'low_box', 'chair', 'table', 'armchair', 'bin'
    sim_type: str  # simulator suite.py type: 'box', 'chair', 'table', 'bin', 'cylinder'
    x_m: float
    y_m: float
    yaw_deg: float
    width_m: float
    depth_m: float
    height_m: float
    role: str = "obstacle"

    @property
    def circumradius_m(self) -> float:
        return math.hypot(self.width_m, self.depth_m) / 2.0

    def to_suite_dict(self) -> dict:
        """Return a dict strictly compatible with rcpt_mujoco & rcpt_isaacsim suite.py."""
        return {
            "id": self.id,
            "type": self.sim_type,
            "x_m": round(float(self.x_m), 3),
            "y_m": round(float(self.y_m), 3),
            "yaw_deg": round(float(self.yaw_deg), 2),
            "width_m": round(float(self.width_m), 3),
            "depth_m": round(float(self.depth_m), 3),
            "height_m": round(float(self.height_m), 3),
        }

    def to_manifest_dict(self) -> dict:
        return {
            **self.to_suite_dict(),
            "asset": self.asset,
            "role": self.role,
        }


@dataclass(frozen=True)
class RouteAnalysis:
    start_xy: tuple[float, float]
    goal_xy: tuple[float, float]
    waypoints: np.ndarray  # (N, 2) resampled world XY
    tangents: np.ndarray  # (N, 2) unit tangent vectors
    normals: np.ndarray  # (N, 2) unit left-hand normals
    arc_lengths: np.ndarray  # (N,) cumulative distance in m
    length_m: float
    direct_distance_m: float
    num_turns: int
    total_yaw_change_deg: float
    min_clearance_m: float


def erode_free(free: np.ndarray, resolution: float, radius_m: float) -> np.ndarray:
    """Conservative circular erosion: cells whose circular footprint of radius_m stays inside free."""
    if radius_m <= 0:
        return free.copy()
    cell_r = radius_m / resolution + math.sqrt(0.5)
    pad = math.ceil(cell_r)
    padded = np.pad(free, pad, constant_values=False)
    valid = free.copy()
    rows, cols = free.shape
    r2 = cell_r * cell_r
    for dy in range(-pad, pad + 1):
        for dx in range(-pad, pad + 1):
            if dx * dx + dy * dy <= r2:
                valid &= padded[pad + dy : pad + dy + rows, pad + dx : pad + dx + cols]
    return valid


def distance_transform_m(free: np.ndarray, resolution: float) -> np.ndarray:
    """Approximate Euclidean distance (metres) from each cell to the nearest obstacle cell."""
    try:
        from scipy.ndimage import distance_transform_edt

        return distance_transform_edt(free) * resolution
    except Exception:
        # Chamfer (3-4-5) fallback if scipy is unavailable
        rows, cols = free.shape
        inf = 1e9
        dist = np.where(free, inf, 0.0)
        for r in range(rows):
            for c in range(cols):
                if dist[r, c] == 0.0:
                    continue
                v = dist[r, c]
                if r > 0:
                    v = min(v, dist[r - 1, c] + 1.0)
                    if c > 0:
                        v = min(v, dist[r - 1, c - 1] + 1.41421356)
                    if c + 1 < cols:
                        v = min(v, dist[r - 1, c + 1] + 1.41421356)
                if c > 0:
                    v = min(v, dist[r, c - 1] + 1.0)
                dist[r, c] = v
        for r in range(rows - 1, -1, -1):
            for c in range(cols - 1, -1, -1):
                if dist[r, c] == 0.0:
                    continue
                v = dist[r, c]
                if r + 1 < rows:
                    v = min(v, dist[r + 1, c] + 1.0)
                    if c > 0:
                        v = min(v, dist[r + 1, c - 1] + 1.41421356)
                    if c + 1 < cols:
                        v = min(v, dist[r + 1, c + 1] + 1.41421356)
                if c + 1 < cols:
                    v = min(v, dist[r, c + 1] + 1.0)
                dist[r, c] = v
        return dist * resolution


def _nearest_free_cell(mask: np.ndarray, col: int, row: int, max_radius: int = 8) -> tuple[int, int] | None:
    rows, cols = mask.shape
    if 0 <= row < rows and 0 <= col < cols and mask[row, col]:
        return (col, row)
    best = None
    best_d2 = max_radius * max_radius + 1
    for dr in range(-max_radius, max_radius + 1):
        rr = row + dr
        if rr < 0 or rr >= rows:
            continue
        for dc in range(-max_radius, max_radius + 1):
            cc = col + dc
            if cc < 0 or cc >= cols:
                continue
            d2 = dr * dr + dc * dc
            if d2 < best_d2 and mask[rr, cc]:
                best_d2 = d2
                best = (cc, rr)
    return best


def astar_2d(
    drivable: np.ndarray,
    grid: OccupancyGrid,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    clearance_m: np.ndarray | None = None,
    clearance_weight: float = 0.08,
) -> np.ndarray | None:
    """8-connected A* on a boolean drivable mask, with mild center-of-corridor preference."""
    sc, sr = grid.cell(start_xy)
    gc, gr = grid.cell(goal_xy)
    start = _nearest_free_cell(drivable, sc, sr, max_radius=6)
    goal = _nearest_free_cell(drivable, gc, gr, max_radius=6)
    if start is None or goal is None:
        return None
    if start == goal:
        return np.asarray([start_xy, goal_xy], dtype=float)

    rows, cols = drivable.shape
    g_score = np.full((rows, cols), np.inf, dtype=np.float64)
    parent = np.full((rows, cols, 2), -1, dtype=np.int32)
    closed = np.zeros((rows, cols), dtype=bool)

    sc, sr = start
    gc, gr = goal
    g_score[sr, sc] = 0.0
    heap: list[tuple[float, int, int]] = [(math.hypot(gc - sc, gr - sr), sc, sr)]

    # (dc, dr, step_cost)
    steps = (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.41421356237), (1, -1, 1.41421356237),
        (-1, 1, 1.41421356237), (1, 1, 1.41421356237),
    )

    while heap:
        _, c, r = heapq.heappop(heap)
        if closed[r, c]:
            continue
        if c == gc and r == gr:
            path_cells = [(c, r)]
            while (c, r) != (sc, sr):
                pc, pr = int(parent[r, c, 0]), int(parent[r, c, 1])
                path_cells.append((pc, pr))
                c, r = pc, pr
            path_cells.reverse()
            arr = np.asarray(path_cells, dtype=float)
            pts = grid.xy(arr[:, 1], arr[:, 0])
            pts[0] = start_xy
            pts[-1] = goal_xy
            return pts
        closed[r, c] = True
        cur_g = g_score[r, c]

        for dc, dr, cost in steps:
            nc, nr = c + dc, r + dr
            if nc < 0 or nc >= cols or nr < 0 or nr >= rows:
                continue
            if closed[nr, nc] or not drivable[nr, nc]:
                continue
            # Prevent diagonal corner-cutting through occupied cells
            if dc != 0 and dr != 0 and not (drivable[r, nc] and drivable[nr, c]):
                continue
            penalty = 0.0
            if clearance_m is not None and clearance_weight > 0:
                cl = float(clearance_m[nr, nc])
                penalty = clearance_weight / (cl + 0.15)
            ng = cur_g + cost + penalty
            if ng < g_score[nr, nc]:
                g_score[nr, nc] = ng
                parent[nr, nc, 0] = c
                parent[nr, nc, 1] = r
                h = math.hypot(gc - nc, gr - nr)
                heapq.heappush(heap, (ng + h, nc, nr))
    return None


def resample_path(path: np.ndarray, spacing: float = 0.15) -> np.ndarray:
    pts = np.asarray(path, dtype=float)
    if len(pts) < 2:
        return pts.copy()
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    cum = np.r_[0.0, np.cumsum(seg)]
    keep = np.r_[True, seg > 1e-9]
    total = float(cum[-1])
    if total < 1e-9:
        return pts[:1]
    n = max(2, math.ceil(total / spacing) + 1)
    samples = np.linspace(0.0, total, n)
    return np.column_stack([np.interp(samples, cum[keep], pts[keep, ax]) for ax in (0, 1)])


def smooth_path_polyline(path: np.ndarray, drivable: np.ndarray, grid: OccupancyGrid) -> np.ndarray:
    """Line-of-sight string-pulling on the A* path so tangents/normals are clean and un-jagged."""
    if len(path) <= 2:
        return path

    def line_clear(p0: np.ndarray, p1: np.ndarray) -> bool:
        dist = float(np.linalg.norm(p1 - p0))
        steps = max(2, math.ceil(dist / (grid.resolution * 0.5)))
        ts = np.linspace(0.0, 1.0, steps)
        xs = p0[0] + ts * (p1[0] - p0[0])
        ys = p0[1] + ts * (p1[1] - p0[1])
        for x, y in zip(xs, ys):
            if not grid.is_free_xy((float(x), float(y)), drivable):
                return False
        return True

    out = [path[0]]
    idx = 0
    n = len(path)
    while idx < n - 1:
        far = n - 1
        while far > idx + 1 and not line_clear(path[idx], path[far]):
            far -= 1
        out.append(path[far])
        idx = far
    return np.asarray(out, dtype=float)


def analyze_route(
    grid: OccupancyGrid,
    drivable: np.ndarray,
    clearance_map: np.ndarray,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    spacing: float = 0.15,
) -> RouteAnalysis | None:
    raw = astar_2d(drivable, grid, start_xy, goal_xy, clearance_m=clearance_map, clearance_weight=0.06)
    if raw is None:
        return None
    pulled = smooth_path_polyline(raw, drivable, grid)
    pts = resample_path(pulled, spacing=spacing)
    diffs = np.diff(pts, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    arc = np.r_[0.0, np.cumsum(seg_lens)]
    length_m = float(arc[-1])

    # Unit tangents & left normals via central differences
    tangents = np.zeros_like(pts)
    if len(pts) >= 2:
        tangents[0] = pts[1] - pts[0]
        tangents[-1] = pts[-1] - pts[-2]
        if len(pts) > 2:
            tangents[1:-1] = pts[2:] - pts[:-2]
    norms = np.linalg.norm(tangents, axis=1, keepdims=True)
    norms = np.where(norms < 1e-9, 1.0, norms)
    tangents = tangents / norms
    normals = np.column_stack([-tangents[:, 1], tangents[:, 0]])

    # Turn count & total yaw change on the string-pulled polyline
    num_turns = 0
    total_yaw_deg = 0.0
    if len(pulled) >= 3:
        pdiffs = np.diff(pulled, axis=0)
        pangles = np.arctan2(pdiffs[:, 1], pdiffs[:, 0])
        for a0, a1 in zip(pangles[:-1], pangles[1:]):
            delta = abs(math.degrees(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))))
            total_yaw_deg += delta
            if delta >= 25.0:
                num_turns += 1

    # Min clearance to obstacles along resampled points
    min_cl = math.inf
    for p in pts:
        c, r = grid.cell((float(p[0]), float(p[1])))
        if grid.in_bounds(c, r):
            min_cl = min(min_cl, float(clearance_map[r, c]))
    if not math.isfinite(min_cl):
        min_cl = 0.0

    return RouteAnalysis(
        start_xy=start_xy,
        goal_xy=goal_xy,
        waypoints=pts,
        tangents=tangents,
        normals=normals,
        arc_lengths=arc,
        length_m=length_m,
        direct_distance_m=math.dist(start_xy, goal_xy),
        num_turns=num_turns,
        total_yaw_change_deg=total_yaw_deg,
        min_clearance_m=min_cl,
    )


def verify_objects_on_route(
    grid: OccupancyGrid,
    base_drivable: np.ndarray,
    objects: Sequence[PlacedObject],
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    robot_radius_m: float,
    min_pass_margin_m: float = 0.12,
    endpoint_buffer_m: float = 0.40,
    min_object_gap_m: float = 0.08,
) -> tuple[bool, np.ndarray | None, float]:
    """Validate that objects sit in free space, do not overlap, and leave a navigable A* route.

    Returns (valid, perturbed_path_xy, perturbed_length_m).
    """
    if not objects:
        return True, None, 0.0

    # 1. Check every object lies inside static free space and clears start/goal
    obj_masks = []
    for obj in objects:
        # Must not block start or goal
        req_end = robot_radius_m + obj.circumradius_m + endpoint_buffer_m
        if math.dist((obj.x_m, obj.y_m), start_xy) < req_end:
            return False, None, 0.0
        if math.dist((obj.x_m, obj.y_m), goal_xy) < req_end:
            return False, None, 0.0

        # Exact OBB footprint must fit inside static free space (small 3 cm wall margin)
        foot = grid.rasterize_obb(obj.x_m, obj.y_m, obj.width_m, obj.depth_m, obj.yaw_deg, inflate_m=0.03)
        if not np.any(foot):
            return False, None, 0.0
        if np.any(foot & ~grid.free):
            return False, None, 0.0
        obj_masks.append(foot)

    # 2. Check no object-object overlap (with min_object_gap_m separation)
    for i in range(len(objects)):
        o1 = objects[i]
        m1 = grid.rasterize_obb(o1.x_m, o1.y_m, o1.width_m, o1.depth_m, o1.yaw_deg, inflate_m=min_object_gap_m / 2)
        for j in range(i + 1, len(objects)):
            o2 = objects[j]
            m2 = grid.rasterize_obb(o2.x_m, o2.y_m, o2.width_m, o2.depth_m, o2.yaw_deg, inflate_m=min_object_gap_m / 2)
            if np.any(m1 & m2):
                return False, None, 0.0

    # 3. Check navigable A* path with robot_radius + min_pass_margin around placed objects
    inflate_r = robot_radius_m + min_pass_margin_m
    perturbed_drivable = base_drivable.copy()
    for obj in objects:
        blocked = grid.rasterize_obb(obj.x_m, obj.y_m, obj.width_m, obj.depth_m, obj.yaw_deg, inflate_m=inflate_r)
        perturbed_drivable &= ~blocked

    # Ensure start & goal nearest drivable cells were not blocked by the new objects
    sc, sr = grid.cell(start_xy)
    gc, gr = grid.cell(goal_xy)
    s_cell = _nearest_free_cell(base_drivable, sc, sr, max_radius=6)
    g_cell = _nearest_free_cell(base_drivable, gc, gr, max_radius=6)
    if s_cell is None or g_cell is None:
        return False, None, 0.0
    if not (perturbed_drivable[s_cell[1], s_cell[0]] and perturbed_drivable[g_cell[1], g_cell[0]]):
        return False, None, 0.0

    path = astar_2d(perturbed_drivable, grid, start_xy, goal_xy, clearance_m=None, clearance_weight=0.0)
    if path is None:
        return False, None, 0.0

    pulled = smooth_path_polyline(path, perturbed_drivable, grid)
    seg_lens = np.linalg.norm(np.diff(pulled, axis=0), axis=1)
    return True, pulled, float(seg_lens.sum())
