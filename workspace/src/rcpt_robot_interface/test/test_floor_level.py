import math

import numpy as np
import pytest

from rcpt_robot_interface.floor_level import level_mount, tilt_from_up
from rcpt_robot_interface.lio_odom_math import rpy_to_matrix

PITCH = 2.8
CONFIGURED = [0.0, 0.0, 1.297, math.pi, math.radians(PITCH), 0.0]   # lio.yaml's mount


def room(height=1.3, seed=0):
    """Points of a 12 x 8 m room in a levelled frame centred on the sensor: floor `height` below, walls, ceiling 1.4 m
    above (the walls and ceiling outnumber the floor, as in a real scan)."""
    rng = np.random.default_rng(seed)
    floor = np.c_[rng.uniform(-6, 6, 4000), rng.uniform(-4, 4, 4000), np.full(4000, -height)]
    ceiling = np.c_[rng.uniform(-6, 6, 3000), rng.uniform(-4, 4, 3000), np.full(3000, 1.4)]
    zs = rng.uniform(-height, 1.4, 6000)
    walls = np.r_[np.c_[np.full(1500, 6.0), rng.uniform(-4, 4, 1500), zs[:1500]],
                  np.c_[np.full(1500, -6.0), rng.uniform(-4, 4, 1500), zs[1500:3000]],
                  np.c_[rng.uniform(-6, 6, 1500), np.full(1500, 4.0), zs[3000:4500]],
                  np.c_[rng.uniform(-6, 6, 1500), np.full(1500, -4.0), zs[4500:]]]
    return np.r_[floor, ceiling, walls] + rng.normal(0, 0.01, (13000, 3))


def as_seen_by(points_level, roll, pitch):
    """The levelled points in the frame of a sensor mounted with this roll and pitch."""
    return points_level @ rpy_to_matrix(roll, pitch, 0.0)    # rows: R.T @ p


def test_tilt_from_up_levels_the_vector():
    up = rpy_to_matrix(0.3, -0.2, 0.0).T @ [0, 0, 1]
    roll, pitch = tilt_from_up(up)
    assert np.allclose(rpy_to_matrix(roll, pitch, 0.0) @ up, [0, 0, 1], atol=1e-9)


@pytest.mark.parametrize('droll, dpitch', [(0.0, 0.0), (1.0, -1.0), (-1.8, 1.5)])
def test_level_mount_finds_the_actual_tilt_and_height(droll, dpitch):
    # the robot stood up a little differently: the true mount is off the configured one by (droll, dpitch) deg
    roll, pitch = math.pi + math.radians(droll), math.radians(PITCH + dpitch)
    mount, info = level_mount(as_seen_by(room(height=1.31), roll, pitch), CONFIGURED)
    assert abs(mount[2] - 1.31) < 0.01
    found = rpy_to_matrix(mount[3], mount[4], 0.0)
    true = rpy_to_matrix(roll, pitch, 0.0)
    assert math.degrees(math.acos(min(1.0, (found @ true.T)[2, 2]))) < 0.1    # same "up" to 0.1 deg
    assert mount[0] == mount[1] == mount[5] == 0.0


def test_level_mount_keeps_x_y_yaw():
    mount, _ = level_mount(as_seen_by(room(), math.pi, math.radians(PITCH)), [0.1, -0.2, 1.3, math.pi, math.radians(PITCH), 0.5])
    assert mount[0] == 0.1 and mount[1] == -0.2 and mount[5] == 0.5


def test_level_mount_refuses_a_tilt_far_from_the_configured_one():
    with pytest.raises(ValueError):
        level_mount(as_seen_by(room(), math.pi + math.radians(6.0), math.radians(PITCH)), CONFIGURED)


def test_level_mount_refuses_a_height_far_from_the_configured_one():
    with pytest.raises(ValueError):
        level_mount(as_seen_by(room(height=1.6), math.pi, math.radians(PITCH)), CONFIGURED)


def test_level_mount_without_a_floor_raises():
    pts = room()
    with pytest.raises(ValueError):
        level_mount(as_seen_by(pts[pts[:, 2] > -1.0], math.pi, math.radians(PITCH)), CONFIGURED)


def test_level_mount_accepts_a_wider_gate():
    # 2026-11-18: the floor 4-5 deg from the configured mount was rejected at 4 deg; lio_odom now passes 6
    true_pitch = math.radians(PITCH - 4.8)
    seen = as_seen_by(room(), math.pi, true_pitch)
    with pytest.raises(ValueError):
        level_mount(seen, CONFIGURED, max_dev_deg=4.0)
    mount, info = level_mount(seen, CONFIGURED, max_dev_deg=6.0)
    assert abs(info['tilt_change_deg'] - 4.8) < 0.1 and abs(mount[4] - true_pitch) < math.radians(0.1)
