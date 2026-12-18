import math

import numpy as np

from rcpt_robot_interface.pose_search import FitScorer, GridMap, choose, near_wall_mask, search

RES = 0.05


def room(width=8.0, height=6.0, features=True):
    """Walls around a width x height room (map origin at its corner); optional asymmetric features inside."""
    w, h = int(width / RES), int(height / RES)
    g = np.zeros((h, w), dtype=int)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    if features:
        g[: int(2.5 / RES), int(5.0 / RES)] = 100                                 # wall stub from the bottom
        g[int(4.0 / RES):int(4.6 / RES), int(1.5 / RES):int(2.3 / RES)] = 100    # a box near the top left
    return GridMap(g, RES, 0.0, 0.0)


def raycast(grid: GridMap, pose, n=360, max_range=10.0, noise=0.01, seed=0):
    """Scan points (base frame) of a 2D LiDAR at `pose`, like pointcloud_to_laserscan's output."""
    rng = np.random.default_rng(seed)
    occ = grid.occupied()
    pts = []
    for a in np.linspace(-math.pi, math.pi, n, endpoint=False):
        wa = pose[2] + a
        for r in np.arange(0.1, max_range, RES / 2):
            x, y = pose[0] + r * math.cos(wa), pose[1] + r * math.sin(wa)
            i, j = int(x / RES), int(y / RES)
            if not (0 <= i < occ.shape[1] and 0 <= j < occ.shape[0]):
                break
            if occ[j, i]:
                r += rng.normal(0, noise)
                pts.append((r * math.cos(a), r * math.sin(a)))
                break
    return np.array(pts)


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def test_near_wall_mask_is_a_disk_without_wraparound():
    occ = np.zeros((9, 9), dtype=bool)
    occ[4, 0] = True                                   # on the left edge
    m = near_wall_mask(occ, 0.1, 0.2)
    assert m[4, 0] and m[4, 2] and m[2, 0] and not m[4, 3] and not m[2, 2]
    assert not m[4, 8] and not m[4, 7]                 # nothing wrapped round to the right edge


def test_true_pose_fits_and_a_turned_one_does_not():
    grid = room()
    true = (3.0, 3.0, math.radians(30))
    pts = raycast(grid, true)
    fine = FitScorer(grid, 0.10)
    assert fine.score(pts, true) > 0.95
    assert fine.score(pts, (3.0, 3.0, math.radians(90))) < 0.5


def test_score_grid_matches_single_scores():
    grid = room()
    pts = raycast(grid, (3.0, 3.0, 0.4))
    fine = FitScorer(grid, 0.10)
    xs, ys = np.array([2.9, 3.0, 3.1]), np.array([2.8, 3.0])
    g = fine.score_grid(pts, xs, ys, 0.4)
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            assert math.isclose(g[j, i], fine.score(pts, (x, y, 0.4)))


def test_search_recovers_a_pose_turned_and_shifted_from_the_guess():
    grid = room()
    true = (3.2, 2.9, math.radians(-66))
    pts = raycast(grid, true)
    guess = (3.6, 2.6, math.radians(-6))               # 0.5 m and 60 deg off, like slam_toolbox's start
    cands = search(pts, guess, FitScorer(grid, 0.10), FitScorer(grid, 0.25), radius=1.0)
    best, why = choose(cands, min_fit=0.7, margin=0.1)
    assert best is not None, why
    assert math.hypot(best.pose[0] - true[0], best.pose[1] - true[1]) < 0.06
    assert angle_diff(best.pose[2], true[2]) < math.radians(2)
    assert best.fit > 0.9


def test_search_refuses_a_symmetric_room():
    grid = room(6.0, 6.0, features=False)              # a bare square: four headings fit equally well
    pts = raycast(grid, (3.0, 3.0, 0.3))
    cands = search(pts, (3.0, 3.0, 0.0), FitScorer(grid, 0.10), FitScorer(grid, 0.25), radius=0.5)
    best, why = choose(cands, min_fit=0.7, margin=0.1)
    assert best is None and why.startswith('ambiguous')


def test_choose_rejects_a_poor_best_fit():
    grid = room()
    pts = raycast(grid, (3.0, 3.0, 0.0))
    far_off = search(pts, (6.5, 1.0, 0.0), FitScorer(grid, 0.10), FitScorer(grid, 0.25), radius=0.3,
                     yaw_range=math.radians(10))
    best, why = choose(far_off, min_fit=0.7, margin=0.1)
    assert best is None and '<' in why


def test_choose_refuses_a_nan_fit():
    # a scan with no usable points scores NaN; `nan < min_fit` is False, so it used to be accepted and published as the pose
    from rcpt_robot_interface.pose_search import Candidate
    best, why = choose([Candidate((1.0, 2.0, 0.0), float('nan'), float('nan'))], 0.6, 0.1)
    assert best is None and 'nan' in why.lower()
