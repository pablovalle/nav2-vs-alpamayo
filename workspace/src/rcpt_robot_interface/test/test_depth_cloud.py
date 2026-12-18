import numpy as np

from rcpt_robot_interface.depth_cloud import above_floor, depth_to_points, drop_body

K = dict(fx=400.0, fy=400.0, cx=320.0, cy=240.0)


def test_centre_pixel_is_straight_ahead():
    d = np.zeros((480, 640), np.uint16)
    d[240, 320] = 1500
    p = depth_to_points(d, **K, step=4)
    assert p.shape == (1, 3) and np.allclose(p[0], [0, 0, 1.5])


def test_offsets_follow_the_pinhole_model():
    d = np.zeros((480, 640), np.uint16)
    d[240 + 40, 320 + 80] = 2000          # 80 px right, 40 px down at 2 m
    p = depth_to_points(d, **K, step=4)
    assert np.allclose(p[0], [80 / 400 * 2, 40 / 400 * 2, 2.0])


def test_range_limits_and_no_return_dropped():
    d = np.zeros((480, 640), np.uint16)
    d[0, 0], d[0, 4], d[0, 8], d[0, 12] = 100, 250, 3500, 0     # too near, ok, too far, no return
    p = depth_to_points(d, **K, step=4, min_m=0.2, max_m=3.0)
    assert len(p) == 1 and abs(p[0, 2] - 0.25) < 1e-6


def test_step_decimates():
    d = np.full((480, 640), 1000, np.uint16)
    assert len(depth_to_points(d, **K, step=4)) == 120 * 160


def test_drop_body_removes_points_near_the_base_at_any_height():
    p = np.array([[0.1, 0.25, 0.6], [0.1, -0.25, 0.6], [0.3, 0.2, 0.05], [0.6, 0.0, 0.3], [-1.0, 1.0, 0.2]], np.float32)
    assert drop_body(p, 0.45).tolist() == [[0.6000000238418579, 0.0, 0.30000001192092896], [-1.0, 1.0, 0.20000000298023224]]


def test_above_floor_keeps_only_the_obstacle_band():
    p = np.array([[1, 0, 0.0], [1, 0, 0.05], [1, 0, 0.10], [1, 0, 0.8], [1, 0, 1.5]], np.float32)
    assert above_floor(p, 0.10, 1.4)[:, 2].tolist() == [np.float32(0.10), np.float32(0.8)]
