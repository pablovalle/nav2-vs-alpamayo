"""Spatial measurements and obstacle placement for paired simulator runs."""

from dataclasses import dataclass
import math

import numpy as np
import yaml

from rcpt_common.raster import read_pgm


def resample(path, spacing=0.15):
    points = np.asarray(path, dtype=float)
    lengths = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    distinct = np.r_[True, np.diff(lengths) > 1e-9]
    length = lengths[-1]
    if length < 1e-9:
        return points[:1]
    sample = np.linspace(0, length, math.ceil(length / spacing) + 1)
    return np.column_stack([np.interp(sample, lengths[distinct], points[distinct, axis]) for axis in (0, 1)])


def frechet_distance(a, b):
    """Discrete Fréchet distance in metres between the two ordered xy paths."""
    previous = np.full(len(b) + 1, np.inf)
    previous[0] = 0.0
    for point in a:
        current = np.full_like(previous, np.inf)
        for column, distance in enumerate(np.linalg.norm(b - point, axis=1), start=1):
            current[column] = max(distance, min(previous[column], previous[column - 1], current[column - 1]))
        previous = current
    return float(previous[-1])


def distance_to_path(points, path):
    """Distance from each xy point to the closest segment of the recorded path."""
    points = np.asarray(points)
    distance_sq = ((points - path[0]) ** 2).sum(axis=1)
    for a, b in zip(path, path[1:]):
        segment = b - a
        length_sq = segment @ segment
        if length_sq > 0:
            offset = points - a
            fraction = np.clip((offset * segment).sum(axis=1) / length_sq, 0, 1)
            np.minimum(distance_sq, ((offset - fraction[:, None] * segment) ** 2).sum(axis=1), out=distance_sq)
    return np.sqrt(distance_sq)


def _clearance(free, resolution, radius):
    # Block centres whose circular footprint could touch a blocked cell.
    cell_radius = radius / resolution + math.sqrt(0.5)
    pad = math.ceil(cell_radius)
    padded = np.pad(free, pad, constant_values=False)
    valid = free.copy()
    rows, cols = free.shape
    for dy in range(-pad, pad + 1):
        for dx in range(-pad, pad + 1):
            if dx * dx + dy * dy <= cell_radius * cell_radius:
                valid &= padded[pad + dy:pad + dy + rows, pad + dx:pad + dx + cols]
    return valid


def _occupancy(path):
    params = yaml.safe_load(path.read_text(encoding='utf-8'))
    shade = read_pgm(path.parent / params['image']) / 255.0
    probability = shade if params['negate'] else 1 - shade
    return probability, params


@dataclass
class PlacementMap:
    free: np.ndarray
    resolution: float
    origin: tuple[float, float, float]

    @classmethod
    def load(cls, site, floor):
        if site.nav_map:
            probability, params = _occupancy(site.nav_map)
            resolution = float(params['resolution'])
            origin = tuple(params['origin'])
            free = probability < float(params['free_thresh'])
            keepout_path = site.nav_map.with_name('keepout.yaml')
            if keepout_path.is_file():
                keepout, mask = _occupancy(keepout_path)
                if (keepout.shape != free.shape or mask['resolution'] != resolution
                        or tuple(mask['origin']) != origin):
                    raise ValueError('the keep-out and navigation grids must align for obstacle placement')
                free &= keepout < float(mask['occupied_thresh'])
            # Group conservative blocks to keep placement checks fast on the survey.
            step = max(1, round(0.10 / resolution))
            rows, cols = free.shape
            padding = ((-rows % step, 0), (0, -cols % step))
            free = np.pad(free, padding, constant_values=False)
            free = free.reshape(free.shape[0] // step, step, free.shape[1] // step, step).all(axis=(1, 3))
            return cls(free, resolution * step, origin)
        return cls.from_floor(floor)

    @classmethod
    def from_floor(cls, floor):
        subdivisions = max(1, round(floor.resolution_m / 0.10))
        free = np.asarray([[cell != '#' for cell in row] for row in floor.grid])
        free = np.repeat(np.repeat(free, subdivisions, axis=0), subdivisions, axis=1)
        return cls(free, floor.resolution_m / subdivisions, (0.0, 0.0, 0.0))

    def xy(self, rows, cols):
        x = (cols + 0.5) * self.resolution
        y = (self.free.shape[0] - rows - 0.5) * self.resolution
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack((ox + c * x - s * y, oy + s * x + c * y), axis=-1)

    def cell(self, xy):
        ox, oy, yaw = self.origin
        x, y = xy[0] - ox, xy[1] - oy
        c, s = math.cos(yaw), math.sin(yaw)
        col = math.floor((c * x + s * y) / self.resolution)
        row = self.free.shape[0] - 1 - math.floor((-s * x + c * y) / self.resolution)
        return col, row

    def _disk(self, xy, radius):
        rows, cols = np.ogrid[:self.free.shape[0], :self.free.shape[1]]
        distance_sq = ((self.xy(rows, cols) - xy) ** 2).sum(axis=2)
        return distance_sq <= (radius + self.resolution * math.sqrt(0.5)) ** 2

    def without_objects(self, objects):
        free = self.free.copy()
        for existing in objects:
            free &= ~self._disk((existing.x_m, existing.y_m), existing.radius_m)
        return free

    def obstacle(self, case, path, settings, *, on_path):
        """Return a feasible cylinder placement, or None when none was found."""
        free = self.without_objects(case.objects)
        radius = settings.obstacle_radius_m
        placeable = _clearance(free, self.resolution, radius)
        if on_path:
            xy = self._on_path(case, path, free, placeable, settings)
        else:
            rows, cols = np.nonzero(placeable)
            points = self.xy(rows, cols)
            distances = distance_to_path(points, path)
            clearance = settings.robot_radius_m + radius + settings.off_path_buffer_m
            candidates = np.flatnonzero(distances >= clearance)
            xy = points[candidates[np.argmin(distances[candidates])]] if candidates.size else None
        if xy is None:
            return None
        return {'x_m': float(xy[0]), 'y_m': float(xy[1]), 'radius_m': radius, 'height_m': 1.0}

    def _on_path(self, case, path, free, placeable, settings):
        from rcpt_routing.astar import astar

        start, goal = self.cell(case.start[:2]), self.cell(case.goal[:2])
        drivable = _clearance(free, self.resolution, settings.robot_radius_m)
        radius = settings.obstacle_radius_m
        clearance = settings.robot_radius_m + radius
        middle = len(path) // 2
        candidates = sorted(range(len(path)), key=lambda index: abs(index - middle))
        seen = set()
        for index in candidates:
            cell = self.cell(path[index])
            col, row = cell
            if cell in seen or not (0 <= row < free.shape[0] and 0 <= col < free.shape[1]):
                continue
            seen.add(cell)
            if not placeable[row, col]:
                continue
            xy = self.xy(row, col)
            if min(math.dist(xy, case.start[:2]), math.dist(xy, case.goal[:2]),
                   math.dist(xy, path[0]), math.dist(xy, path[-1])) < clearance + 0.25:
                continue
            if distance_to_path([xy], path)[0] >= clearance:
                continue
            alternative = drivable & ~self._disk(xy, clearance)
            grid = [row.tobytes().decode('ascii') for row in np.where(alternative, 46, 35).astype(np.uint8)]
            if astar(grid, start, goal):
                return xy
        return None
