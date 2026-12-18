"""Route planning on a FloorMap. Pure functions, no ROS."""
from __future__ import annotations

import re
from dataclasses import dataclass, field

from rcpt_common.floor_map import FloorMap

from .astar import astar, describe_path


@dataclass
class Plan:
    success: bool
    waypoints: list[str] = field(default_factory=list)   # "x,y" of start, every corner, goal
    directions: list[str] = field(default_factory=list)
    distance_m: float = 0.0
    error: str = ''


def plan_route(fm: FloorMap, origin: str, destination: str) -> Plan:
    """origin: a place name, a grid cell "x,y" (where the robot is), or '' for the map's start. A route from the
    destination itself succeeds with no directions."""
    cell = re.fullmatch(r'\s*(\d+)\s*,\s*(\d+)\s*', origin or '')
    if cell:
        start = (int(cell[1]), int(cell[2]))
        if not fm.is_free(*start):
            return Plan(False, error=f'origin cell {origin!r} is not free')
    else:
        o = fm.resolve(origin or fm.start)
        if o is None:
            return Plan(False, error=f'unknown origin {origin!r}')
        start = fm.places[o]
    d = fm.resolve(destination)
    if d is None:
        return Plan(False, error=f'unknown destination {destination!r}')
    path = astar(fm.grid, start, fm.places[d])
    if path is None:
        return Plan(False, error=f'no route from {origin or fm.start} to {d}')
    corners = [path[0]] + [
        b for a, b, c in zip(path, path[1:], path[2:])
        if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1])
    ] + [path[-1]]
    return Plan(
        True,
        [f'{x},{y}' for x, y in corners],
        describe_path(path, fm.resolution_m),
        (len(path) - 1) * fm.resolution_m,
    )
