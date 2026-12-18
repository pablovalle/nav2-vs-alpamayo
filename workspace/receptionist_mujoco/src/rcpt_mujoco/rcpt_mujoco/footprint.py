"""Distances and occupancy checks for an oriented rectangular footprint."""

import math

import numpy as np


def rectangle_clearance(pose, point, footprint):
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    local = np.array([c * dx + s * dy, -s * dx + c * dy])
    corners = np.asarray(footprint)
    low, high = corners.min(axis=0), corners.max(axis=0)
    outside = np.maximum(np.maximum(low - local, local - high), 0.0)
    if outside.any():
        return float(np.linalg.norm(outside))
    return -float(np.minimum(local - low, high - local).min())


def footprint_cells(pose, footprint, resolution, origin):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    corners = np.asarray(footprint) @ np.array([[c, s], [-s, c]]) + [x, y]
    low = np.floor((corners.min(axis=0) - origin) / resolution).astype(int)
    high = np.floor((corners.max(axis=0) - origin) / resolution).astype(int)
    axes = (np.array([c, s]), np.array([-s, c]))
    for col in range(low[0], high[0] + 1):
        for row in range(low[1], high[1] + 1):
            center = np.asarray(origin) + resolution * np.array([col + 0.5, row + 0.5])
            intersects = True
            for axis in axes:
                projected = corners @ axis
                radius = resolution * np.abs(axis).sum() / 2
                value = center @ axis
                if value + radius < projected.min() or value - radius > projected.max():
                    intersects = False
                    break
            if intersects:
                yield col, row
