"""Pure logic for the FAST-LIO odometry adapter (numpy only, no ROS).

FAST-LIO reports T_ci_b: the pose of its IMU frame `body` in `camera_init`, which is `body` at start-up. With the
IMU's mounting pose in the robot base, T_base_imu, and `odom` defined as the base at start-up:
    T_odom_ci   = T_base_imu                                  (static)
    T_odom_base = T_base_imu @ T_ci_b @ inv(T_base_imu)
Nav2 is 2D, so the base pose is flattened to (x, y, yaw); a walking humanoid's sway in z/roll/pitch is dropped."""
from __future__ import annotations

import math

import numpy as np


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(r: np.ndarray) -> tuple[float, float, float, float]:
    """(x, y, z, w) of a rotation matrix (Shepperd's method, stable for all angles)."""
    t = np.trace(r)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, s / 4)
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + r[i, i] - r[j, j] - r[k, k])
    q = [0.0, 0.0, 0.0]
    q[i], q[j], q[k] = s / 4, (r[j, i] + r[i, j]) / s, (r[k, i] + r[i, k]) / s
    return (q[0], q[1], q[2], (r[k, j] - r[j, k]) / s)


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def transform(rotation: np.ndarray, translation) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rotation, translation
    return t


def mount_transform(xyz_rpy) -> np.ndarray:
    """T_base_imu from [x, y, z, roll, pitch, yaw] (metres, radians), as in a URDF joint."""
    x, y, z, roll, pitch, yaw = (float(v) for v in xyz_rpy)
    return transform(rpy_to_matrix(roll, pitch, yaw), (x, y, z))


def base_in_odom(t_ci_b: np.ndarray, t_base_imu: np.ndarray) -> np.ndarray:
    return t_base_imu @ t_ci_b @ np.linalg.inv(t_base_imu)


def relevel_origin(t_odom_ci: np.ndarray, t_ci_b: np.ndarray, old_mount: np.ndarray, new_mount: np.ndarray) -> np.ndarray:
    """The LIO origin's pose in odom (`t_odom_ci`, before any stitch offset) after the mount was re-measured mid-run as
    `new_mount`, the IMU being at `t_ci_b` now: the base keeps its planar pose (x, y, yaw), the IMU gets the new mount's
    height and tilt above it. Afterwards base pose = new t_odom_ci @ t_ci_b @ inv(new_mount), flat. So a floor the LIO's
    attitude has drifted from (or a robot that stood up again with another tilt) is level again in the scan."""
    x, y, yaw = flatten(t_odom_ci @ t_ci_b @ np.linalg.inv(old_mount))
    return transform(rpy_to_matrix(0.0, 0.0, yaw), (x, y, 0.0)) @ new_mount @ np.linalg.inv(t_ci_b)


def flatten(t: np.ndarray) -> tuple[float, float, float]:
    """(x, y, yaw) of a 3D pose; yaw from the heading of the x axis projected on the ground plane."""
    return float(t[0, 3]), float(t[1, 3]), math.atan2(t[1, 0], t[0, 0])


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def compose2d(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    """Planar pose a then b, both (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse2d(a: tuple[float, float, float]) -> tuple[float, float, float]:
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2])


def planar_matrix(pose: tuple[float, float, float]) -> np.ndarray:
    x, y, yaw = pose
    return transform(rpy_to_matrix(0.0, 0.0, yaw), (x, y, 0.0))


def level_to_mount_height(t_odom_ci: np.ndarray, t_ci_b: np.ndarray, height: float) -> np.ndarray:
    """`t_odom_ci` with its z shifted so the IMU (`body`) sits `height` above the base plane: (t_odom_ci @ t_ci_b)[2, 3] == height.
    The LIO's height estimate drifts (2026-11-12: the IMU read 1.421 m above base_footprint, the mount is 1.245 m), which
    moves the floor 0.18 m up in the scan's frame, and the floor ends up in /scan as obstacles. The robot walks on one floor,
    so its height above it is the mount's."""
    out = t_odom_ci.copy()
    out[2, 3] += height - (t_odom_ci @ t_ci_b)[2, 3]
    return out


class ResetStitcher:
    """Keeps the odometry continuous when the LIO restarts at its origin (a reset after a failed registration, or the
    node respawned): a jump larger than the robot can move between two messages is taken as a restart, and later poses
    are re-anchored onto the last good one, moved on by `bridge` (the motion during the gap, from GapBridge) when given.
    `offset` is the planar pose of the new LIO origin in `odom`.
    The G1 walks at most 0.4 m/s and g1_bridge stops it once the odometry is 0.5 s stale, so a real move between two
    poses stays far below the default thresholds (unless someone pushes the robot)."""

    def __init__(self, max_jump_m: float = 0.5, max_jump_rad: float = 0.5):
        self.max_jump_m, self.max_jump_rad = max_jump_m, max_jump_rad
        self.offset = (0.0, 0.0, 0.0)
        self.resets = 0
        self._last_raw = None
        self._last_out = None

    def update(self, raw: tuple[float, float, float], bridge=None) -> tuple[tuple[float, float, float], bool]:
        """(stitched pose, whether this pose started a new segment) for a flattened LIO pose. `bridge`: a callable
        returning the planar motion (dx, dy, dyaw, in the frame of the last good pose) since the last good pose; it is
        only called on a restart."""
        reset = False
        if self._last_raw is not None:
            jump = math.hypot(raw[0] - self._last_raw[0], raw[1] - self._last_raw[1])
            if jump > self.max_jump_m or abs(wrap(raw[2] - self._last_raw[2])) > self.max_jump_rad:
                moved = bridge() if bridge is not None else (0.0, 0.0, 0.0)
                self.offset = compose2d(compose2d(self._last_out, moved), inverse2d(raw))
                self.resets += 1
                reset = True
        out = compose2d(self.offset, raw)
        self._last_raw, self._last_out = raw, out
        return out, reset


def planar_twist(prev: tuple[float, float, float], cur: tuple[float, float, float],
                 dt: float) -> tuple[float, float, float]:
    """(vx, vy, wz) in the base frame between two flattened poses dt seconds apart."""
    if dt <= 0:
        return 0.0, 0.0, 0.0
    dx, dy = cur[0] - prev[0], cur[1] - prev[1]
    c, s = math.cos(prev[2]), math.sin(prev[2])
    return (c * dx + s * dy) / dt, (-s * dx + c * dy) / dt, wrap(cur[2] - prev[2]) / dt


def yaw_rate_in_base(gyro, mount_rotation: np.ndarray) -> float:
    """The base's yaw rate (rad/s) from the IMU's angular velocity (its own frame) and its mounting rotation in the base.
    The base's own tilt while walking is ignored (a few degrees: well under 1 % of the rate)."""
    return float((mount_rotation @ np.asarray(gyro, dtype=float))[2])


class GapBridge:
    """The robot's planar motion while the LIO was not reporting, so a restart is stitched on where the robot is now
    rather than where the LIO last saw it. Heading: the IMU's yaw rate integrated over the gap (it keeps streaming when
    the scans stall; on 2026-11-13, in a replay, RKO-LIO reset twice in a 39 deg/s turn and the turn made in the gaps,
    tens of degrees, was lost). Position: the last LIO velocity (base frame) held over the gap, capped at `max_speed`
    (a guess, but the G1 turning on the spot hardly moves; leg odometry would do better). Gaps longer than `max_gap_s` are
    bridged for the heading only up to the IMU data kept (`keep_s`)."""

    def __init__(self, keep_s: float = 5.0, max_speed: float = 0.6, max_gap_s: float = 3.0):
        self.keep_s, self.max_speed, self.max_gap_s = keep_s, max_speed, max_gap_s
        self._rates: list[tuple[float, float]] = []   # (t, yaw rate in the base), time-ordered

    def add_rate(self, t: float, wz: float):
        if self._rates and t <= self._rates[-1][0]:
            return                                     # out of order or duplicate
        self._rates.append((t, wz))
        while self._rates and self._rates[0][0] < t - self.keep_s:
            self._rates.pop(0)

    def turn(self, t0: float, t1: float) -> float:
        """Integral of the yaw rate over [t0, t1] (trapezoids, clipped to the interval); 0 without data."""
        pts = self._rates
        if t1 <= t0 or len(pts) < 2:
            return 0.0
        total = 0.0
        for (ta, wa), (tb, wb) in zip(pts, pts[1:]):
            lo, hi = max(ta, t0), min(tb, t1)
            if hi <= lo:
                continue
            # rate at lo and hi by linear interpolation within [ta, tb]
            f = lambda tt: wa + (wb - wa) * (tt - ta) / (tb - ta)  # noqa: E731
            total += 0.5 * (f(lo) + f(hi)) * (hi - lo)
        return total

    def motion(self, t0: float, t1: float, velocity: tuple[float, float, float]) -> tuple[float, float, float]:
        """(dx, dy, dyaw) from t0 (the last good LIO pose) to t1 (the restart), in the frame of the pose at t0."""
        dt = max(0.0, min(t1 - t0, self.max_gap_s))
        dyaw = self.turn(t0, t1)
        vx, vy = velocity[0], velocity[1]
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
        # move along the arc: the mean heading over the gap is half the turn
        c, s = math.cos(dyaw / 2), math.sin(dyaw / 2)
        return (c * vx - s * vy) * dt, (s * vx + c * vy) * dt, wrap(dyaw)
