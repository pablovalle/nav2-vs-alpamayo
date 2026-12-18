"""How the real G1 follows velocity commands and how its odometry and localisation err, for the planar simulator.

Pure logic, no ROS or MuJoCo. The numbers come from the robot (see the receptionist's CLAUDE.md and
docs/g1_robot_day_2026-10-28.md); `eval/g1/fit_motion.py` refits the response from a run bag:

- Response (run_20261116-115351, Nav2 driving through g1_bridge; 78 s of commands the robot followed): forward speed
  0.82 x commanded with a 0.1 s delay and a 0.3 s first-order lag; turning 0.6 x commanded (the robot day's ~2/3)
  with a 0.2 s lag. The robot day measured 0.95 x forward at 0.2 m/s, so the forward gain may fall with speed.
- The G1 does not step below ~0.1 m/s forward or ~0.25 rad/s turning on the spot (g1_bridge raises Nav2's slower
  commands to 0.15 m/s and 0.4 rad/s); 0.4 rad/s commanded sometimes turned at only ~0.2.
- Turning on the spot it creeps forward: ~0.2 m per radian actually turned on 2026-11-16 (LIO, 90 deg turns ended
  ~0.3 m away, forward-left); the robot day saw less (~0.05 m/rad).
- Walking straight its heading drifts: +4.7 deg over 1.25 m on the robot day (3.8 deg/m), direction unknown per run.
- Odometry (RKO-LIO through lio_odom): 10 Hz, ~25 ms behind the scan, slow scale and heading drift.
- Localisation (slam_toolbox on the pose graph): map -> odom corrected a few times a second, p95 error 6.5 cm
  on the map's own recording.

Not modelled: RKO-LIO resets and their gaps, localisation loss, the turn commands the robot ignored for tens of
seconds on 2026-11-16 (cause unknown), stepping sway (the articulated G1 model has it).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import random

Velocity = tuple[float, float, float]
Pose = tuple[float, float, float]


@dataclass(frozen=True)
class MotionParams:
    vx_gain: float = 0.82
    vx_tau_s: float = 0.3
    vx_delay_s: float = 0.1
    wz_gain: float = 0.6
    wz_tau_s: float = 0.2
    wz_delay_s: float = 0.0
    min_step_vx: float = 0.1          # m/s: slower forward/backward commands do not make it step
    min_step_wz: float = 0.25         # rad/s: the same for turning on the spot (walking, any turn rate works)
    creep_m_per_rad: float = 0.2      # forward creep while turning on the spot, per radian turned
    drift_deg_per_m: float = 3.8      # std of the per-run heading drift while walking
    drift_change_s: float = 20.0      # how fast that drift wanders (Ornstein-Uhlenbeck time constant)
    stop_below: float = 0.02          # the lagged speed snaps to zero below this once the command is zero


@dataclass(frozen=True)
class OdometryParams:
    rate_hz: float = 10.0
    latency_s: float = 0.025
    distance_scale_std: float = 0.01   # per-run scale error of the odometry's distance
    turn_scale_std: float = 0.01       # per-run scale error of its heading change
    heading_walk_deg: float = 0.3      # random walk of its heading, deg per sqrt(s) while moving
    correction_hz: float = 2.0         # how often localisation updates map -> odom
    map_xy_std_m: float = 0.03         # localisation error, per correction
    map_yaw_std_deg: float = 0.5


def _wrap(a: float) -> float:
    return math.remainder(a, math.tau)


class _Lag:
    """Pure delay then a first-order lag."""

    def __init__(self, tau_s: float, delay_s: float, dt: float):
        self.alpha = 1.0 if tau_s <= 0 else dt / (tau_s + dt)
        self.queue = deque([0.0] * max(0, round(delay_s / dt)))
        self.value = 0.0

    def step(self, command: float) -> float:
        if self.queue:
            self.queue.append(command)
            command = self.queue.popleft()
        self.value += self.alpha * (command - self.value)
        return self.value


class G1Motion:
    """Commanded body velocity (what LocoClient.Move got) -> the body velocity the G1 actually walks at."""

    def __init__(self, dt: float, params: MotionParams | None = None, rng: random.Random | None = None):
        self.p = p = params or MotionParams()
        self.dt = dt
        self.rng = rng or random.Random(0)
        self._vx = _Lag(p.vx_tau_s, p.vx_delay_s, dt)
        self._vy = _Lag(p.vx_tau_s, p.vx_delay_s, dt)
        self._wz = _Lag(p.wz_tau_s, p.wz_delay_s, dt)
        self.drift = math.radians(self.rng.gauss(0.0, p.drift_deg_per_m))   # rad of heading per metre walked

    def step(self, command: Velocity) -> Velocity:
        p = self.p
        vx_cmd, vy_cmd, wz_cmd = command
        walking = abs(vx_cmd) >= p.min_step_vx or abs(vy_cmd) >= p.min_step_vx
        if not walking:
            vx_cmd = vy_cmd = 0.0
            if abs(wz_cmd) < p.min_step_wz:
                wz_cmd = 0.0
        vx = self._vx.step(p.vx_gain * vx_cmd)
        vy = self._vy.step(p.vx_gain * vy_cmd)
        wz = self._wz.step(p.wz_gain * wz_cmd)
        if not any(command):
            for lag in (self._vx, self._vy, self._wz):
                if abs(lag.value) < p.stop_below:
                    lag.value = 0.0
            vx, vy, wz = self._vx.value, self._vy.value, self._wz.value
        # Ornstein-Uhlenbeck wander of the heading drift, keeping its spread.
        a = self.dt / p.drift_change_s
        self.drift += -a * self.drift + math.radians(p.drift_deg_per_m) * math.sqrt(2 * a) * self.rng.gauss(0.0, 1.0)
        speed = math.hypot(vx, vy)
        wz += self.drift * speed
        if not walking:
            vx += p.creep_m_per_rad * abs(wz)
        return vx, vy, wz


class OdometryModel:
    """True planar pose -> what lio_odom publishes (odom frame) and what localisation publishes (map -> odom).

    Both frames start at the true start pose's frame (odom = map at t = 0, as the simulator always had)."""

    def __init__(self, start: Pose, params: OdometryParams | None = None, rng: random.Random | None = None):
        self.p = p = params or OdometryParams()
        self.rng = rng or random.Random(1)
        self.distance_scale = 1.0 + self.rng.gauss(0.0, p.distance_scale_std)
        self.turn_scale = 1.0 + self.rng.gauss(0.0, p.turn_scale_std)
        self._true = start
        self.odom: Pose = start
        self.map_to_odom: Pose = (0.0, 0.0, 0.0)
        self._pending: deque[tuple[float, float, Pose]] = deque()   # (publish at, stamp, pose)
        self._next_sample = 0.0
        self._next_correction = 0.0
        self.published: tuple[float, Pose] | None = None              # latest (stamp, odom pose) ready to publish

    def update(self, t: float, true_pose: Pose, dt: float) -> None:
        """Advance with the simulator's true pose at time t (call every simulator step)."""
        p = self.p
        x0, y0, yaw0 = self._true
        x1, y1, yaw1 = true_pose
        c, s = math.cos(yaw0), math.sin(yaw0)
        fwd, left = c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0)
        turn = _wrap(yaw1 - yaw0)
        self._true = true_pose
        ox, oy, oyaw = self.odom
        moved = fwd or left or turn
        turn *= self.turn_scale
        if moved:
            turn += math.radians(p.heading_walk_deg) * math.sqrt(dt) * self.rng.gauss(0.0, 1.0)
        fwd, left = fwd * self.distance_scale, left * self.distance_scale
        mid = oyaw + turn / 2
        c, s = math.cos(mid), math.sin(mid)
        self.odom = (ox + c * fwd - s * left, oy + s * fwd + c * left, _wrap(oyaw + turn))

        if t + 1e-9 >= self._next_sample:
            self._next_sample = t + 1.0 / p.rate_hz
            self._pending.append((t + p.latency_s, t, self.odom))
        while self._pending and self._pending[0][0] <= t + 1e-9:
            _, stamp, pose = self._pending.popleft()
            self.published = (stamp, pose)
        if t + 1e-9 >= self._next_correction:
            self._next_correction = t + 1.0 / p.correction_hz
            self.map_to_odom = self._correction(true_pose)

    def _correction(self, true_pose: Pose) -> Pose:
        """map -> odom such that map -> odom -> base is the true pose plus localisation noise."""
        p = self.p
        x, y, yaw = true_pose
        x += self.rng.gauss(0.0, p.map_xy_std_m)
        y += self.rng.gauss(0.0, p.map_xy_std_m)
        yaw += math.radians(self.rng.gauss(0.0, p.map_yaw_std_deg))
        ox, oy, oyaw = self.odom
        dyaw = _wrap(yaw - oyaw)
        c, s = math.cos(dyaw), math.sin(dyaw)
        return x - (c * ox - s * oy), y - (s * ox + c * oy), dyaw


def compose(a: Pose, b: Pose) -> Pose:
    """a ∘ b for planar poses (b expressed in a's frame)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], _wrap(a[2] + b[2])
