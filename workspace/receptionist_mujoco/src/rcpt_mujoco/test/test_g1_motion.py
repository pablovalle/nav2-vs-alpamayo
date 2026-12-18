import math
import random

import pytest

from rcpt_mujoco.g1_motion import G1Motion, MotionParams, OdometryModel, OdometryParams, compose

DT = 0.01


def run(motion, command, seconds):
    out = None
    for _ in range(round(seconds / DT)):
        out = motion.step(command)
    return out


def no_drift(**overrides):
    return MotionParams(drift_deg_per_m=0.0, **overrides)


def test_steady_state_follows_the_gains():
    motion = G1Motion(DT, no_drift())
    vx, vy, wz = run(motion, (0.4, 0.0, 0.0), 3.0)
    assert vx == pytest.approx(0.82 * 0.4, rel=1e-3) and vy == 0.0 and wz == 0.0
    motion = G1Motion(DT, no_drift())
    vx, _, wz = run(motion, (0.0, 0.0, 0.8), 3.0)
    assert wz == pytest.approx(0.6 * 0.8, rel=1e-3)
    assert vx == pytest.approx(0.2 * wz, rel=1e-3)   # creep while turning on the spot


def test_delay_and_lag():
    motion = G1Motion(DT, no_drift())
    assert run(motion, (0.4, 0.0, 0.0), 0.09)[0] == 0.0          # still inside the 0.1 s delay
    vx = run(motion, (0.4, 0.0, 0.0), 0.31)[0]                   # one time constant after the delay
    assert 0.5 * 0.328 < vx < 0.75 * 0.328


def test_slow_commands_do_not_step():
    motion = G1Motion(DT, no_drift())
    assert run(motion, (0.08, 0.0, 0.0), 2.0) == (0.0, 0.0, 0.0)
    assert run(motion, (0.0, 0.0, 0.2), 2.0) == (0.0, 0.0, 0.0)
    # A slow turn while walking still turns.
    assert run(motion, (0.3, 0.0, 0.2), 2.0)[2] == pytest.approx(0.12, rel=1e-3)


def test_stops_after_a_zero_command():
    motion = G1Motion(DT, no_drift())
    run(motion, (0.4, 0.0, 0.5), 3.0)
    assert run(motion, (0.0, 0.0, 0.0), 2.0) == (0.0, 0.0, 0.0)


def test_heading_drift_while_walking():
    rates = []
    for seed in range(200):
        motion = G1Motion(DT, MotionParams(drift_change_s=1e9), random.Random(seed))
        wz = run(motion, (0.4, 0.0, 0.0), 3.0)[2]
        rates.append(math.degrees(wz) / (0.82 * 0.4))   # deg per metre
    spread = math.sqrt(sum(r * r for r in rates) / len(rates))
    assert 3.0 < spread < 4.6


def test_odometry_without_errors_is_the_truth_at_10_hz():
    params = OdometryParams(distance_scale_std=0, turn_scale_std=0, heading_walk_deg=0, map_xy_std_m=0,
                            map_yaw_std_deg=0)
    model = OdometryModel((1.0, 2.0, 0.5), params)
    stamps = []
    for i in range(1, 101):
        t = i * DT
        true = (1.0 + 0.3 * t, 2.0, 0.5 + 0.2 * t)
        model.update(t, true, DT)
        if model.published and (not stamps or model.published[0] != stamps[-1]):
            stamps.append(model.published[0])
    assert model.odom == pytest.approx(true, abs=1e-3)   # midpoint integration of a sideways-sliding path
    assert model.map_to_odom == pytest.approx((0, 0, 0), abs=1e-3)
    assert len(stamps) == 10   # 10 Hz over 1 s
    assert compose(model.map_to_odom, model.odom) == pytest.approx(true, abs=1e-3)


def test_odometry_drifts_and_localisation_corrects_it():
    params = OdometryParams(distance_scale_std=0.05, map_xy_std_m=0.0, map_yaw_std_deg=0.0)
    model = OdometryModel((0.0, 0.0, 0.0), params, random.Random(3))
    true = (0.0, 0.0, 0.0)
    for i in range(1, 2001):   # 20 s at 0.5 m/s along x
        true = (0.5 * i * DT, 0.0, 0.0)
        model.update(i * DT, true, DT)
    assert math.dist(model.odom[:2], true[:2]) > 0.05                    # the odometry alone is off
    assert compose(model.map_to_odom, model.odom) == pytest.approx(true, abs=0.05)
