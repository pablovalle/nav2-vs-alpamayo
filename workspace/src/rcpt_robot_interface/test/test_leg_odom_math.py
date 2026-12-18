import math

import pytest

from rcpt_robot_interface.leg_odom_math import DeadReckoning, VelocityWindow, twist_covariance, wrap


def test_window_averages_and_resets():
    w = VelocityWindow(period_s=0.1)
    outs = [w.add(i * 0.002, 0.2 + (0.3 if i % 2 else -0.3), 0.0, 0.1) for i in range(51)]
    got = [o for o in outs if o is not None]
    assert len(got) == 1
    (vx, vy, wz), n = got[0]
    assert n == 51 and vx == pytest.approx(0.2 + 0.3 * 25 / 51 - 0.3 * 26 / 51)
    assert vy == 0.0 and wz == pytest.approx(0.1)
    assert w.add(0.102, 1.0, 0.0, 0.0) is None        # a new window starts


def test_window_drops_partial_after_gap_and_nonfinite():
    w = VelocityWindow(period_s=0.1, max_gap_s=0.2)
    for i in range(40):
        w.add(i * 0.002, 5.0, 0.0, 0.0)
    assert w.add(0.0, float('nan'), 0.0, 0.0) is None
    t0 = 1.0                                          # gap: the old 5 m/s samples are dropped
    outs = [w.add(t0 + i * 0.002, 0.1, 0.0, 0.0) for i in range(51)]
    (vx, _, _), n = [o for o in outs if o is not None][0]
    assert vx == pytest.approx(0.1) and n == 51


def test_dead_reckoning_relative_to_first_yaw():
    dr = DeadReckoning()
    dr.update(0.0, 0.0, 0.0, math.radians(-77))
    for k in range(1, 11):                            # 1 s forward at 0.2 m/s along the start heading
        x, y, yaw = dr.update(k * 0.1, 0.2, 0.0, math.radians(-77))
    assert (x, y, yaw) == pytest.approx((0.2, 0.0, 0.0), abs=1e-9)
    for k in range(11, 21):                           # turned +90 deg (across the +-180 wrap of the raw yaw is fine)
        x, y, yaw = dr.update(k * 0.1, 0.2, 0.0, math.radians(13))
    assert yaw == pytest.approx(math.pi / 2)
    assert x == pytest.approx(0.2 + 0.02 * math.cos(math.pi / 4), abs=1e-9)   # first step at the halfway heading
    assert y == pytest.approx(0.02 * math.sin(math.pi / 4) + 0.18, abs=1e-9)


def test_wrap_and_covariance():
    assert wrap(math.radians(190)) == pytest.approx(math.radians(-170))
    c = twist_covariance(0.01, 0.0025)
    assert len(c) == 36 and c[0] == c[7] == 0.01 and c[35] == 0.0025 and c[14] == 1e6 and c[1] == 0.0
