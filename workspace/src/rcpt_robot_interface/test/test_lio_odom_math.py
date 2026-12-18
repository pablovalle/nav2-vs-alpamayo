import math

import numpy as np
import pytest

from rcpt_robot_interface.lio_odom_math import (GapBridge, ResetStitcher, base_in_odom, compose2d, flatten, inverse2d,
                                                matrix_to_quat, mount_transform, planar_matrix, planar_twist,
                                                quat_to_matrix, relevel_origin, rpy_to_matrix, transform,
                                                yaw_rate_in_base)


def test_quaternion_round_trip():
    for rpy in [(0, 0, 0), (0.3, -0.2, 2.9), (math.pi, 0, 0), (0, 0, -math.pi + 1e-3), (1.2, 0.4, -0.7)]:
        r = rpy_to_matrix(*rpy)
        assert np.allclose(quat_to_matrix(*matrix_to_quat(r)), r, atol=1e-9)


def test_odometry_is_identity_at_start():
    mount = mount_transform([0.1, 0.0, 0.46, 0.0, 0.3, 0.0])   # IMU tilted 0.3 rad, 0.46 m up
    assert np.allclose(base_in_odom(np.eye(4), mount), np.eye(4))


def test_tilted_imu_still_gives_planar_motion():
    # Robot drives 1 m forward and turns 90 deg left; an IMU pitched down by 0.5 rad sees that in its own tilted frame.
    mount = mount_transform([0.2, 0.0, 0.5, 0.0, 0.5, 0.0])
    true_base = transform(rpy_to_matrix(0, 0, math.pi / 2), (1.0, 0.0, 0.0))
    t_ci_b = np.linalg.inv(mount) @ true_base @ mount           # what FAST-LIO would report
    x, y, yaw = flatten(base_in_odom(t_ci_b, mount))
    assert (x, y, yaw) == pytest.approx((1.0, 0.0, math.pi / 2), abs=1e-9)


def test_flatten_ignores_sway():
    swaying = transform(rpy_to_matrix(0.08, -0.06, 0.4), (2.0, 1.0, 0.03))
    x, y, yaw = flatten(swaying)
    assert (x, y) == (2.0, 1.0)
    assert yaw == pytest.approx(0.4, abs=0.01)


def test_planar_twist_in_base_frame():
    # facing +y, moving +y at 0.5 m/s and turning 0.2 rad/s -> forward speed 0.5 in the base frame
    vx, vy, wz = planar_twist((0.0, 0.0, math.pi / 2), (0.0, 0.05, math.pi / 2 + 0.02), 0.1)
    assert (vx, vy, wz) == pytest.approx((0.5, 0.0, 0.2), abs=1e-9)


def test_planar_twist_wraps_yaw():
    _, _, wz = planar_twist((0.0, 0.0, math.pi - 0.01), (0.0, 0.0, -math.pi + 0.01), 0.1)
    assert wz == pytest.approx(0.2, abs=1e-9)
    assert planar_twist((0, 0, 0), (1, 1, 1), 0.0) == (0.0, 0.0, 0.0)


def test_compose_and_inverse_2d():
    a, b = (1.0, 2.0, 0.7), (-0.4, 0.3, -2.0)
    assert np.allclose(compose2d(a, inverse2d(a)), (0, 0, 0), atol=1e-12)
    # agrees with 4x4 matrices
    assert np.allclose(planar_matrix(compose2d(a, b)), planar_matrix(a) @ planar_matrix(b), atol=1e-12)


def test_planar_offset_commutes_with_flatten():
    # Re-anchoring after flattening equals flattening the re-anchored 3D pose (lio_odom does the former).
    offset = (0.5, -1.2, 2.4)
    pose3d = transform(rpy_to_matrix(0.05, -0.08, 1.1), (2.0, 3.0, 0.4))
    assert np.allclose(flatten(planar_matrix(offset) @ pose3d), compose2d(offset, flatten(pose3d)), atol=1e-9)


def test_stitcher_passes_normal_motion_through():
    s = ResetStitcher()
    for i in range(50):
        pose = (0.04 * i, 0.01 * i, 0.02 * i)            # 0.4 m/s and 0.2 rad/s at 10 Hz
        out, reset = s.update(pose)
        assert not reset and np.allclose(out, pose)
    assert s.resets == 0


def test_stitcher_continues_after_a_restart_at_the_origin():
    s = ResetStitcher()
    path = ([(0.1 * i, 0.0, 0.0) for i in range(31)] + [(3.0, 0.0, math.pi / 2 * i / 10) for i in range(1, 11)]
            + [(3.0, 0.1 * i, math.pi / 2) for i in range(1, 6)])
    for pose in path:
        last, _ = s.update(pose)
    assert np.allclose(last, (3.0, 0.5, math.pi / 2))
    # LIO restarts: its origin is where the robot is now, facing its new x axis
    out, reset = s.update((0.0, 0.0, 0.0))
    assert reset and s.resets == 1 and np.allclose(out, last)
    # walking 0.5 m forward in the new LIO frame = 0.5 m along +y in odom (the robot faces +y)
    for i in range(1, 6):
        out, reset = s.update((0.1 * i, 0.0, 0.0))
        assert not reset
    assert np.allclose(out, (3.0, 1.0, math.pi / 2), atol=1e-9)


def test_stitcher_takes_a_large_turn_as_a_restart():
    s = ResetStitcher()
    s.update((1.0, 1.0, 2.0))
    out, reset = s.update((1.0, 1.0, 0.0))                # same place, heading jumped 2 rad
    assert reset and np.allclose(out, (1.0, 1.0, 2.0))


def test_level_to_mount_height_cancels_the_lios_z_drift():
    from rcpt_robot_interface.lio_odom_math import level_to_mount_height
    mount = mount_transform([0.0, 0.0, 1.245, 3.1377, 0.1451, 0.0])
    t_ci_b = transform(np.eye(3), (2.0, -1.0, 0.176))            # the LIO believes it rose 17.6 cm
    t_odom_ci = planar_matrix((5.0, 3.0, 0.4)) @ mount
    assert abs((t_odom_ci @ t_ci_b)[2, 3] - 1.245) > 0.05         # drifted: the body is no longer at its mounting height
    fixed = level_to_mount_height(t_odom_ci, t_ci_b, mount[2, 3])
    assert abs((fixed @ t_ci_b)[2, 3] - 1.245) < 1e-9
    assert np.allclose(fixed[:2, :], t_odom_ci[:2, :]) and np.allclose(fixed[:3, :3], t_odom_ci[:3, :3])   # x, y, rotation untouched


def test_yaw_rate_through_upside_down_mount():
    # the G1's MID-360 is mounted upside down (roll pi): a left turn of the base reads as a negative z rate in the IMU
    r = mount_transform([0, 0, 1.245, math.pi, 0.0, 0.0])[:3, :3]
    assert yaw_rate_in_base((0.0, 0.0, -0.5), r) == pytest.approx(0.5)
    tilted = mount_transform([0, 0, 1.245, 3.1377, 0.1451, 0.0])[:3, :3]   # the measured mount
    assert yaw_rate_in_base((0.0, 0.0, -0.5), tilted) == pytest.approx(0.5, rel=0.02)


def test_gap_bridge_integrates_the_turn_over_the_gap_only():
    b = GapBridge()
    for i in range(301):                       # 0..3 s at 100 Hz: 0.2 rad/s, then 0.7 rad/s from 1 s on
        t = i * 0.01
        b.add_rate(t, 0.2 if t < 1.0 else 0.7)
    assert b.turn(1.0, 2.2) == pytest.approx(0.7 * 1.2, abs=1e-3)
    assert b.turn(0.5, 1.5) == pytest.approx(0.2 * 0.5 + 0.7 * 0.5, abs=0.01)
    assert b.turn(2.0, 2.0) == 0.0 and GapBridge().turn(0, 1) == 0.0


def test_gap_bridge_keeps_only_recent_rates_and_ignores_out_of_order():
    b = GapBridge(keep_s=1.0)
    for i in range(300):
        b.add_rate(i * 0.01, 1.0)
    b.add_rate(0.5, 99.0)                       # late duplicate: ignored
    assert b.turn(0.0, 2.99) == pytest.approx(1.0 * 1.0, abs=0.02)   # only the last second is kept


def test_gap_bridge_motion_turns_and_caps_speed():
    b = GapBridge(max_speed=0.6)
    for i in range(201):
        b.add_rate(i * 0.01, math.pi / 2)        # quarter turn per second
    dx, dy, dyaw = b.motion(0.0, 1.0, (0.0, 0.0, 0.0))   # turning on the spot
    assert (dx, dy) == pytest.approx((0.0, 0.0)) and dyaw == pytest.approx(math.pi / 2, abs=1e-3)
    dx, dy, _ = b.motion(0.0, 1.0, (2.0, 0.0, 0.0))      # 2 m/s capped to 0.6, along the mean heading (45 deg)
    assert math.hypot(dx, dy) == pytest.approx(0.6) and dx == pytest.approx(dy, abs=1e-3)


def test_restart_is_stitched_with_the_bridged_motion():
    s = ResetStitcher()
    s.update((1.0, 0.0, 0.0))
    s.update((1.1, 0.0, 0.0))
    # the LIO restarts at its origin after the robot turned 0.8 rad on the spot during the gap
    out, reset = s.update((0.0, 0.0, 0.0), lambda: (0.0, 0.0, 0.8))
    assert reset and out == pytest.approx((1.1, 0.0, 0.8))
    out, _ = s.update((0.1, 0.0, 0.0))           # then 0.1 m forward in the LIO's new frame = along the new heading
    assert out == pytest.approx((1.1 + 0.1 * math.cos(0.8), 0.1 * math.sin(0.8), 0.8))
    called = []
    s.update((0.2, 0.0, 0.0), lambda: called.append(1) or (0, 0, 0))
    assert not called                            # the bridge is only asked on a restart


def test_relevel_origin_keeps_the_base_pose_and_sets_the_new_tilt():
    old = mount_transform([0.05, 0.0, 1.30, math.pi, math.radians(5.5), 0.0])
    new = mount_transform([0.05, 0.0, 1.27, math.pi, math.radians(7.0), 0.0])
    # walked and turned; the LIO's attitude drifted by 1 deg of roll on the way
    t_ci_b = transform(rpy_to_matrix(math.radians(1.0), 0.0, 0.0), (0, 0, 0)) @ base_in_odom(
        mount_transform([3.0, -1.0, 0.0, 0.0, 0.0, 0.8]), old)
    before = flatten(old @ t_ci_b @ np.linalg.inv(old))
    ci = relevel_origin(old, t_ci_b, old, new)
    body = ci @ t_ci_b
    assert np.allclose(flatten(body @ np.linalg.inv(new)), before)
    base = body @ np.linalg.inv(new)            # flat at z = 0: the IMU sits exactly at the new mount above it
    assert np.allclose(base[:3, 2], [0, 0, 1]) and abs(base[2, 3]) < 1e-9
