"""Maths for leg_odom (no ROS): the G1's own state estimate (/odommodestate, unitree_go/SportModeState, ~500 Hz) as a
planar body-frame velocity for an odometry filter.

What the recordings of 2026-10-28 showed (docs/g1_robot_day_2026-10-28.md): `velocity` is in the body frame (walking at
heading -77 deg reads vx ~0.18, vy ~0) and its integral matches FAST-LIO's distance (1.35 vs 1.25 m), while `position`
covers about half the real distance, so only the velocity is worth fusing. `stamp` is always zero (receipt time is used),
`imu_state.gyroscope` is all zeros, `yaw_speed` and `imu_state.rpy` are filled; `yaw_speed` under-reads turns (332 vs
387 deg of IMU yaw on the outback2 walk), so the yaw rate comes from the IMU yaw. The velocity swings with each step
(0.54 m/s spikes while walking at 0.19), so it is averaged over a short window before publishing."""
import math


class VelocityWindow:
    """Means of (vx, vy, wz) over consecutive windows of `period_s`: add samples, and `add` returns the mean (and the
    window's sample count) once a window is full. A gap longer than `max_gap_s` between samples drops the partial
    window, so a stall does not average old motion into the next output."""

    def __init__(self, period_s: float = 0.1, max_gap_s: float = 0.2):
        self.period_s, self.max_gap_s = period_s, max_gap_s
        self._start = None
        self._last = None
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0

    def add(self, t: float, vx: float, vy: float, wz: float):
        if not all(math.isfinite(v) for v in (vx, vy, wz)):
            return None
        if self._last is not None and (t < self._last or t - self._last > self.max_gap_s):
            self._start, self._sum, self._n = None, [0.0, 0.0, 0.0], 0
        self._last = t
        if self._start is None:
            self._start = t
        self._sum = [s + v for s, v in zip(self._sum, (vx, vy, wz))]
        self._n += 1
        if t - self._start < self.period_s:
            return None
        mean, n = tuple(s / self._n for s in self._sum), self._n
        self._start, self._sum, self._n = None, [0.0, 0.0, 0.0], 0
        return mean, n


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class DeadReckoning:
    """Planar pose from body-frame velocity and the robot IMU's absolute yaw, relative to the first sample (x forward,
    yaw 0 there). For comparing against the LIO offline only: a filter should take the velocity, not this pose."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self._yaw0 = None
        self._t = None

    def update(self, t: float, vx: float, vy: float, imu_yaw: float):
        if self._yaw0 is None:
            self._yaw0 = imu_yaw
        yaw = wrap(imu_yaw - self._yaw0)
        if self._t is not None and t > self._t:
            dt = t - self._t
            mid = self.yaw + wrap(yaw - self.yaw) / 2       # heading halfway through the step
            self.x += (vx * math.cos(mid) - vy * math.sin(mid)) * dt
            self.y += (vx * math.sin(mid) + vy * math.cos(mid)) * dt
        self._t, self.yaw = t, yaw
        return self.x, self.y, self.yaw


def twist_covariance(var_v: float, var_wz: float, big: float = 1e6) -> list[float]:
    """6x6 row-major covariance for (vx, vy, vz, wx, wy, wz): the measured axes get their variance, the rest `big`
    (robot_localization ignores them anyway unless configured to fuse them)."""
    diag = [var_v, var_v, big, big, big, var_wz]
    return [diag[i] if i == j else 0.0 for i in range(6) for j in range(6)]
