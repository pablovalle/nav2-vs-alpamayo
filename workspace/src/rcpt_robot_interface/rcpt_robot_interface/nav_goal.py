"""Pure logic for the Nav2 escort adapter: place id -> map-frame goal, Nav2 status -> Escort result."""
from __future__ import annotations

import math
from dataclasses import dataclass

from rcpt_common.floor_map import FloorMap

# action_msgs/GoalStatus values (copied so this module needs no ROS)
STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 4, 5, 6


@dataclass(frozen=True)
class Goal:
    x: float
    y: float
    qz: float  # yaw as a z-axis quaternion (qx = qy = 0)
    qw: float


def goal_for(fm: FloorMap, place: str) -> Goal | None:
    """Map-frame goal for a canonical place id (or alias), or None if the place has no pose."""
    pid = fm.resolve(place) or place
    if pid not in fm.poses:
        return None
    x, y, yaw = fm.poses[pid]
    return Goal(x, y, math.sin(yaw / 2), math.cos(yaw / 2))


def goal_candidates(fm: FloorMap, place: str) -> list[tuple[str, Goal]]:
    pid = fm.resolve(place) or place
    poses = fm.candidates.get(pid, {})
    if not poses:
        goal = goal_for(fm, pid)
        return [(pid, goal)] if goal is not None else []
    return [(name, Goal(x, y, math.sin(yaw/2), math.cos(yaw/2)))
            for name, (x, y, yaw) in poses.items()]


def shortest_reachable(costs: dict[str, float | None]) -> str | None:
    valid = [(cost, name) for name, cost in costs.items()
             if cost is not None and math.isfinite(cost) and cost >= 0]
    return min(valid)[1] if valid else None


def outcome(status: int, distance_m: float | None = None, arrive_max_m: float = float('inf')) -> tuple[bool, str]:
    """Escort (success, message) for a finished navigate_to_pose goal. `distance_m` is the robot's distance from the goal
    in the map frame when Nav2 finished (None = unknown): a success further than `arrive_max_m` is not believed. Nav2
    Humble's controller ignores a failed map -> odom transform of the goal and checks the robot against (0, 0) in odom
    instead, so with stale odometry right after a LIO reset (the robot near the odom origin) it reports "Reached the
    goal!" at once (2026-11-16 on the G1: 13 m from the storage room)."""
    if status == STATUS_SUCCEEDED:
        if distance_m is not None and distance_m > arrive_max_m:
            return False, f'Nav2 reported arrival {distance_m:.1f} m from the goal'
        return True, 'arrived'
    if status == STATUS_CANCELED:
        return False, 'cancelled'
    if status == STATUS_ABORTED:
        return False, 'navigation failed'
    return False, f'navigation ended with status {status}'


def heading_error(goal: Goal, robot_yaw: float) -> float:
    """Signed turn (rad, -pi..pi, positive = counter-clockwise) from the robot's yaw to the goal's."""
    err = 2 * math.atan2(goal.qz, goal.qw) - robot_yaw
    return math.atan2(math.sin(err), math.cos(err))
