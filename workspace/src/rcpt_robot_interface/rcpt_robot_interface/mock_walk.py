"""Where the mock robot is along a grid path after walking for some time. Pure logic, no ROS (mock_robot.py)."""
from __future__ import annotations

Cell = tuple[int, int]


def walk_state(path: list[Cell], resolution_m: float, speed_mps: float, elapsed_s: float) -> tuple[Cell, float]:
    """(cell reached, metres left) after elapsed_s along path (start cell first) at speed_mps. The robot is in a
    cell until it has walked the whole step to the next one."""
    total = (len(path) - 1) * resolution_m
    walked = min(max(elapsed_s, 0.0) * speed_mps, total)
    return path[int(walked // resolution_m + 1e-9)], total - walked
