import math

import numpy as np
import pytest

from rcpt_robot_interface.people_tracker import StaticMap, Tracker, TrackerParams, clusters, people_from_scan

INC = 0.0087
BEAMS = 723
AMIN = -3.14159


def scan_of(circles, walls_x=None, robot=(0.0, 0.0, 0.0)):
    """Ranges from `robot` to circles [(x, y, r)] and optional vertical walls at x = each value (no walls: inf)."""
    ranges = np.full(BEAMS, np.inf)
    for i in range(BEAMS):
        a = AMIN + i * INC + robot[2]
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for cx, cy, r in circles:
            ox, oy = robot[0] - cx, robot[1] - cy
            b = ox * dx + oy * dy
            c = ox * ox + oy * oy - r * r
            disc = b * b - c
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if t > 0.4:
                    best = min(best, t)
        for wx in walls_x or ():
            if abs(dx) > 1e-9:
                t = (wx - robot[0]) / dx
                if t > 0.4:
                    best = min(best, t)
        ranges[i] = best
    return ranges


def test_clusters_split_people_and_drop_walls():
    p = TrackerParams()
    pts = np.array([[1.0, y] for y in np.linspace(-0.2, 0.2, 6)] + [[2.0, y] for y in np.linspace(0.8, 1.2, 6)]
                   + [[3.0, y] for y in np.linspace(-3, 3, 60)])
    found = clusters(pts, p, wrap=False)
    assert len(found) == 2
    assert found[0][0] == pytest.approx([1.0, 0.0], abs=1e-6)
    assert found[1][0] == pytest.approx([2.0, 1.0], abs=1e-6)


def test_static_map_marks_points_near_walls():
    # 10 x 10 cells of 0.1 m, origin (0, 0); one occupied column at x = 0.5 m.
    grid = np.zeros((10, 10), int)
    grid[:, 5] = 100
    m = StaticMap(grid.ravel(), 10, 10, 0.1, (0.0, 0.0), margin_m=0.2)
    static = m.is_static(np.array([[0.55, 0.5], [0.35, 0.5], [0.15, 0.5], [5.0, 5.0]]))
    assert static.tolist() == [True, True, False, True]   # the wall, 0.2 m from it, clear, off the map


def test_a_walking_person_is_tracked_with_their_velocity():
    tracker = Tracker()
    tracks = []
    for k in range(30):                                   # 3 s at 10 Hz, walking +y at 1.2 m/s, 3 m ahead
        t = k * 0.1
        tracks = people_from_scan(tracker, None, t, scan_of([(3.0, -1.5 + 1.2 * t * 0.5, 0.2)]), AMIN, INC,
                                  (0.0, 0.0, 0.0))
    assert len(tracks) == 1
    tr, = tracks
    assert tr.velocity == pytest.approx((0.0, 0.6), abs=0.1)
    assert tr.moving


def test_a_standing_person_is_not_moving_and_the_robots_motion_cancels():
    tracker = Tracker()
    for k in range(30):                                   # the robot walks +x at 0.4 m/s towards a standing person
        t = k * 0.1
        robot = (0.4 * t, 0.0, 0.0)
        tracks = people_from_scan(tracker, None, t, scan_of([(4.0, 0.5, 0.2)], robot=robot), AMIN, INC, robot)
    tr, = tracks
    assert tr.speed < 0.15 and not tr.moving


def test_map_walls_are_not_tracked():
    grid = np.zeros((100, 100), int)
    grid[:, 80] = 100                                     # a wall at x = 8.0 m in a 10 x 10 m map, origin (-2, -5)
    static = StaticMap(grid.ravel(), 100, 100, 0.1, (-2.0, -5.0), margin_m=0.2)
    tracker = Tracker()
    for k in range(10):
        tracks = people_from_scan(tracker, static, k * 0.1, scan_of([(3.0, 0.0, 0.2)], walls_x=[6.0]), AMIN, INC,
                                  (0.0, 0.0, 0.0))
    assert len(tracks) == 1 and tracks[0].position == pytest.approx((3.0 - 0.2 + 0.05, 0.0), abs=0.1)


def test_tracks_are_forgotten_after_they_vanish():
    tracker = Tracker()
    for k in range(5):
        people_from_scan(tracker, None, k * 0.1, scan_of([(2.0, 0.0, 0.2)]), AMIN, INC, (0.0, 0.0, 0.0))
    assert len(tracker.confirmed()) == 1
    people_from_scan(tracker, None, 2.5, scan_of([]), AMIN, INC, (0.0, 0.0, 0.0))   # > forget_s after the last hit
    assert tracker.confirmed() == []
