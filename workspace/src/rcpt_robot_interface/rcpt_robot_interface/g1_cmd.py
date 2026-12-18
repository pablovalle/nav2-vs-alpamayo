"""Pure logic for the G1 bridge: Nav2's cmd_vel -> unitree_sdk2py LocoClient calls, with speed limits and watchdogs.

Every control tick either re-sends Move(vx, vy, wz) (the SDK's Move lasts 1 s, so a fresh command must keep coming)
or, once, StopMove() when the last command is older than cmd_timeout_s or is zero. If the bridge or Nav2 dies, the
watchdog stops the robot within cmd_timeout_s, and the SDK's own 1 s duration stops it even if the bridge hangs.

Two more watchdogs, after the G1 circled on 2026-11-04 when the odometry died mid-escort (Nav2 kept turning toward a
heading its frozen pose never reached): no Move while the odometry is older than odom_timeout_s (or has never come),
and once a turn has been commanded for stuck_turn_cmd_rad (the integral of |wz|) while the odometry's heading changed by
less than stuck_turn_ratio of it, Move is blocked until the commands stop (Nav2 aborts or a new goal starts after a
pause). Relative to the command, not a fixed angle per time: Nav2 turns slowly near a goal (on 2026-11-04 a fixed
10 deg in 5 s stopped a real final turn). `block_reason` says why moves are held.

And `set_halt(True)` (localisation lost: the scan-to-map fit's rolling mean is below the limit, see loss_detector.FitAverage):
no Move, StopMove at once, until `set_halt(False)`. Walking on a wrong pose took the robot into a wall (2026-11-12)."""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Limits:
    max_vx: float = 0.6        # m/s forward (0.4 until 2026-11-12, x1.5 with Nav2's cruise 0.45); g1_control walked at 0.3 with a 0.5 cap
    min_vx: float = -0.1       # m/s backwards (Nav2 backs up during recoveries); 0 forbids it
    max_vy: float = 0.0        # m/s sideways; 0 = differential (set >0 only with Nav2's omni motion model)
    max_wz: float = 1.2        # rad/s (0.6 until 2026-11-16, then 0.8 = g1_control's cap; Nav2 turns at up to 1.2)
    deadband: float = 0.01     # |v| below this counts as zero
    min_move_vx: float = 0.15  # m/s: a forward command below this (Nav2's slow final approach) is raised to it,
    #                            since the G1 does not step on 0.1 m/s (2026-11-06); 0 disables
    min_move_wz: float = 0.4   # rad/s: the same for turning, either direction; 0 disables (0.25 until 2026-11-16: turns
    #                            slowed to ~0.3 by the collision monitor did not turn the G1)
    cmd_timeout_s: float = 0.3
    odom_timeout_s: float = 0.5        # 0 disables the odometry watchdog
    stuck_turn_cmd_rad: float = 1.2    # commanded turn before judging (~46 deg done at the G1's ~2/3 rate; 0.75 until 2026-11-16,
    #                                    raised with max_wz so a 1.2 rad/s turn still gets ~1 s to start); 0 disables
    stuck_turn_ratio: float = 0.2      # heading change below this fraction of the commanded turn = stuck


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class LocoClientLike:
    """The part of unitree_sdk2py.g1.loco.g1_loco_client.LocoClient the bridge uses."""
    def Move(self, vx: float, vy: float, vyaw: float, continous_move: bool = False): ...
    def StopMove(self): ...


class G1Driver:
    def __init__(self, client: LocoClientLike, limits: Limits | None = None):
        self.client = client
        self.limits = limits or Limits()
        self._cmd = (0.0, 0.0, 0.0)
        self._cmd_time: float | None = None
        self._moving = False
        self._odom_time: float | None = None
        self._yaw: float | None = None
        self._turn: tuple[float, float] | None = None   # (commanded |turn|, |heading change|) so far in this turn, rad
        self._tick_time: float | None = None
        self._stuck = False
        self._halt = False
        self.block_reason: str | None = None

    def clamp(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        lim = self.limits
        out = (_clamp(vx, lim.min_vx, lim.max_vx), _clamp(vy, -lim.max_vy, lim.max_vy),
               _clamp(wz, -lim.max_wz, lim.max_wz))
        vx, vy, wz = (0.0 if abs(v) < lim.deadband else v for v in out)
        if 0 < vx < lim.min_move_vx:
            vx = min(lim.min_move_vx, lim.max_vx)
        if 0 < abs(wz) < lim.min_move_wz:
            wz = math.copysign(min(lim.min_move_wz, lim.max_wz), wz)
        return vx, vy, wz

    def on_cmd_vel(self, vx: float, vy: float, wz: float, now: float) -> None:
        self._cmd, self._cmd_time = self.clamp(vx, vy, wz), now

    def on_odom(self, yaw: float, now: float) -> None:
        """Heading of the base in the odometry frame (rad), at receipt time."""
        if self._turn is not None and self._yaw is not None:
            self._turn = (self._turn[0], self._turn[1] + abs(_wrap(yaw - self._yaw)))
        self._yaw, self._odom_time = yaw, now

    def set_halt(self, halted: bool) -> None:
        self._halt = halted

    def _blocked(self, now: float, dt: float) -> str | None:
        lim = self.limits
        if self._halt:
            return 'localisation lost'
        if lim.odom_timeout_s > 0 and (self._odom_time is None or now - self._odom_time > lim.odom_timeout_s):
            return 'odometry stale' if self._odom_time is not None else 'no odometry yet'
        if lim.stuck_turn_cmd_rad > 0:
            wz = abs(self._cmd[2])
            if wz == 0.0:
                self._turn = None
            else:
                cmd, done = self._turn or (0.0, 0.0)
                self._turn = (cmd + wz * dt, done)
                if self._turn[0] >= lim.stuck_turn_cmd_rad and done < lim.stuck_turn_ratio * self._turn[0]:
                    self._stuck = True
        return 'turn without heading change' if self._stuck else None

    def tick(self, now: float) -> str:
        """Call at the control rate. Returns what was sent: 'move', 'stop', 'idle' or 'blocked' (a watchdog holds a
        fresh command; see block_reason)."""
        fresh = self._cmd_time is not None and now - self._cmd_time <= self.limits.cmd_timeout_s
        active = fresh and any(self._cmd)
        dt = 0.0 if self._tick_time is None else min(now - self._tick_time, 0.5)
        self._tick_time = now
        if not active:
            self._stuck, self._turn = False, None   # commands stopped: a new goal starts with a clean slate
        self.block_reason = self._blocked(now, dt) if active else None
        if active and self.block_reason is None:
            self.client.Move(*self._cmd)
            self._moving = True
            return 'move'
        if self._moving:
            self.client.StopMove()
            self._moving = False
            return 'stop'
        return 'blocked' if self.block_reason else 'idle'

    def shutdown(self) -> None:
        self.client.StopMove()
        self._moving = False
