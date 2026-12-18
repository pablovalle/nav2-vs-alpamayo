import math

import pytest

from rcpt_robot_interface.g1_cmd import G1Driver, Limits

NO_WATCHDOGS = dict(odom_timeout_s=0.0, stuck_turn_cmd_rad=0.0)   # for the cmd_vel tests; the watchdogs are tested below


class FakeLoco:
    def __init__(self):
        self.calls = []

    def Move(self, vx, vy, vyaw, continous_move=False):
        self.calls.append(('Move', vx, vy, vyaw, continous_move))

    def StopMove(self):
        self.calls.append(('StopMove',))


def test_fresh_command_is_resent_every_tick():
    loco = FakeLoco()
    d = G1Driver(loco, Limits(**NO_WATCHDOGS))
    d.on_cmd_vel(0.3, 0.0, 0.4, now=0.0)
    assert [d.tick(0.05), d.tick(0.10)] == ['move', 'move']
    assert loco.calls == [('Move', 0.3, 0.0, 0.4, False)] * 2   # never continuous: SDK stops it after 1 s


def test_watchdog_stops_once_when_commands_stop():
    loco = FakeLoco()
    d = G1Driver(loco, Limits(cmd_timeout_s=0.3, **NO_WATCHDOGS))
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.0)
    assert d.tick(0.2) == 'move'
    assert d.tick(0.35) == 'stop'
    assert d.tick(0.40) == 'idle'
    assert loco.calls[-1] == ('StopMove',) and loco.calls.count(('StopMove',)) == 1


def test_zero_command_stops():
    loco = FakeLoco()
    d = G1Driver(loco, Limits(**NO_WATCHDOGS))
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.0)
    d.tick(0.05)
    d.on_cmd_vel(0.0, 0.0, 0.004, now=0.1)    # below the deadband
    assert d.tick(0.15) == 'stop'


def test_no_command_ever_sends_nothing():
    loco = FakeLoco()
    assert G1Driver(loco).tick(5.0) == 'idle'
    assert loco.calls == []


def test_limits_clamp_and_forbid_sideways_by_default():
    d = G1Driver(FakeLoco(), Limits(max_vx=0.4, min_vx=-0.1, max_wz=0.6))
    assert d.clamp(2.0, 0.5, -3.0) == (0.4, 0.0, -0.6)
    assert d.clamp(-1.0, 0.0, 0.0) == (-0.1, 0.0, 0.0)
    assert d.clamp(0.0, 0.3, 0.0) == (0.0, 0.0, 0.0)


def test_sideways_allowed_when_configured():
    assert G1Driver(FakeLoco(), Limits(max_vy=0.2)).clamp(0.0, 0.5, 0.0) == (0.0, 0.2, 0.0)


def test_shutdown_always_stops():
    loco = FakeLoco()
    G1Driver(loco).shutdown()
    assert loco.calls == [('StopMove',)]


def test_no_move_before_odometry_and_stop_when_it_goes_stale():
    loco = FakeLoco()
    d = G1Driver(loco, Limits(odom_timeout_s=0.5))
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.0)
    assert d.tick(0.05) == 'blocked' and d.block_reason == 'no odometry yet' and loco.calls == []
    d.on_odom(0.0, now=0.1)
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.1)
    assert d.tick(0.15) == 'move'
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.65)
    assert d.tick(0.7) == 'stop' and d.block_reason == 'odometry stale'   # last odometry 0.6 s old
    d.on_odom(0.0, now=0.72)
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.72)
    assert d.tick(0.75) == 'move'                                         # fresh again: moves again


def drive_turn(d, yaw_rate, seconds, wz=0.3, t0=0.0, dt=0.05):
    """Nav2 commands a turn at wz rad/s while the odometry reports yaw advancing at yaw_rate; returns tick results."""
    out, t = [], t0
    while t < t0 + seconds - 1e-9:
        d.on_odom(yaw_rate * (t - t0), now=t)
        d.on_cmd_vel(0.0, 0.0, wz, now=t)
        out.append(d.tick(t))
        t += dt
    return out


def test_turn_with_frozen_heading_is_stopped():
    loco = FakeLoco()
    d = G1Driver(loco, Limits(stuck_turn_cmd_rad=0.75, stuck_turn_ratio=0.2, min_move_wz=0.0))   # 0.3 sent as is
    ticks = drive_turn(d, yaw_rate=0.0, seconds=4.0)      # odometry alive but its heading never changes (the circling)
    first_stop = ticks.index('stop')
    assert ticks[:first_stop] == ['move'] * first_stop and 2.4 <= first_stop * 0.05 <= 2.6   # 0.75 rad at 0.3 rad/s
    assert ticks[-1] == 'blocked' and d.block_reason == 'turn without heading change'
    d.tick(5.0)                                           # commands stop (Nav2 aborted): the latch clears
    assert drive_turn(d, yaw_rate=0.2, seconds=1.0, t0=6.0)[-1] == 'move'


def test_real_turn_is_not_stopped():
    d = G1Driver(FakeLoco(), Limits())
    assert set(drive_turn(d, yaw_rate=0.2, seconds=12.0)) == {'move'}   # 2/3 of 0.3 rad/s, as the G1 turns


def test_slow_final_turn_is_not_stopped():
    # 2026-11-04 at spot 2: Nav2 turned slowly near the goal and the G1 did ~9 deg in 5 s; a fixed angle per time
    # stopped it. Commanded 0.05 rad/s, done at 2/3 of that.
    d = G1Driver(FakeLoco(), Limits(min_move_wz=0.0))   # the stuck check at a very slow commanded turn
    assert set(drive_turn(d, yaw_rate=0.033, wz=0.05, seconds=30.0)) == {'move'}


def test_heading_change_counts_across_the_wrap():
    d = G1Driver(FakeLoco(), Limits(stuck_turn_cmd_rad=0.3, stuck_turn_ratio=0.2))
    d.on_odom(math.pi - 0.1, now=0.0)
    for k in range(21):                                   # 1 s at 0.3 rad/s commanded
        t = k * 0.05
        if k == 10:
            d.on_odom(-math.pi + 0.1, now=t)              # +0.2 rad through +-pi, not -6.08
        d.on_cmd_vel(0.0, 0.0, 0.3, now=t)
        result = d.tick(t)
    assert result == 'move'


def test_slow_commands_are_raised_to_the_minimum_the_g1_steps_at():
    d = G1Driver(FakeLoco(), Limits(min_move_vx=0.15, min_move_wz=0.25))
    assert d.clamp(0.05, 0.0, 0.0) == (0.15, 0.0, 0.0)
    assert d.clamp(0.0, 0.0, -0.1) == (0.0, 0.0, -0.25)
    assert d.clamp(0.1, 0.0, 0.1) == (0.15, 0.0, 0.25)     # both axes at once
    assert d.clamp(0.3, 0.0, 0.5) == (0.3, 0.0, 0.5)       # faster commands are untouched
    assert d.clamp(0.005, 0.0, 0.005) == (0.0, 0.0, 0.0)   # under the deadband = stop, not a minimum step
    assert d.clamp(-0.05, 0.0, 0.0) == (-0.05, 0.0, 0.0)   # reversing is never raised


def test_minimum_can_be_disabled():
    d = G1Driver(FakeLoco(), Limits(min_move_vx=0.0, min_move_wz=0.0))
    assert d.clamp(0.05, 0.0, 0.1) == (0.05, 0.0, 0.1)


def test_halt_stops_at_once_and_holds_until_released():
    loco = FakeLoco()
    d = G1Driver(loco, Limits(**NO_WATCHDOGS))
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.0)
    assert d.tick(0.05) == 'move'
    d.set_halt(True)
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.10)
    assert d.tick(0.10) == 'stop' and d.block_reason == 'localisation lost'
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.15)
    assert d.tick(0.15) == 'blocked' and ('Move', 0.3, 0.0, 0.0, False) not in loco.calls[2:]
    d.set_halt(False)
    d.on_cmd_vel(0.3, 0.0, 0.0, now=0.20)
    assert d.tick(0.20) == 'move'
