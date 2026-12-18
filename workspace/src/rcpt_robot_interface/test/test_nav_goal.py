import math
from pathlib import Path

import pytest

from rcpt_common.floor_map import load_floor_map
from rcpt_robot_interface.nav_goal import (STATUS_ABORTED, STATUS_CANCELED, STATUS_SUCCEEDED, goal_for,
                                           outcome)

MAP = Path(__file__).parents[2] / 'rcpt_bringup' / 'maps' / 'example_floor.yaml'


def test_goal_from_place_pose():
    g = goal_for(load_floor_map(MAP), '2.14')
    assert (g.x, g.y) == (25.0, 7.0)
    # yaw 90 deg -> quaternion (0, 0, sin 45, cos 45)
    assert g.qz == pytest.approx(math.sqrt(0.5)) and g.qw == pytest.approx(math.sqrt(0.5))


def test_goal_accepts_alias():
    assert goal_for(load_floor_map(MAP), 'biblioteca') == goal_for(load_floor_map(MAP), 'library')


def test_goal_missing_for_unknown_place():
    assert goal_for(load_floor_map(MAP), 'the moon') is None


def test_outcome():
    assert outcome(STATUS_SUCCEEDED) == (True, 'arrived')
    assert outcome(STATUS_CANCELED) == (False, 'cancelled')
    assert outcome(STATUS_ABORTED)[0] is False


def test_success_far_from_the_goal_is_a_failure():
    # Nav2 Humble's false "Reached the goal!" with stale odometry: 13 m away
    assert outcome(STATUS_SUCCEEDED, 13.3, 1.0) == (False, 'Nav2 reported arrival 13.3 m from the goal')
    assert outcome(STATUS_SUCCEEDED, 0.4, 1.0) == (True, 'arrived')
    assert outcome(STATUS_SUCCEEDED, None, 1.0) == (True, 'arrived')   # pose unknown: trust Nav2


def test_heading_error_is_the_shortest_signed_turn():
    import math
    from rcpt_robot_interface.nav_goal import Goal, heading_error
    g = lambda yaw: Goal(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))  # noqa: E731
    assert heading_error(g(0.0), 0.0) == pytest.approx(0.0)
    assert heading_error(g(0.0), math.radians(90)) == pytest.approx(-math.pi / 2)
    assert heading_error(g(0.0), math.radians(179)) == pytest.approx(math.radians(-179))
    assert heading_error(g(math.radians(170)), math.radians(-170)) == pytest.approx(math.radians(-20))   # across the wrap
