import math

import pytest

from rcpt_mujoco.social_force import Agent, Walker

DT = 0.01
ROBOT_RADIUS = 0.32


def run(walker, seconds, robot=None, others_fn=None, walls=(), t0=0.0):
    """Step a walker; robot is a function of time -> Agent. Returns the closest centre distance to the robot."""
    closest = math.inf
    for i in range(round(seconds / DT)):
        t = t0 + i * DT
        r = robot(t) if robot else None
        walker.step(t, DT, robot=r, others=others_fn(t) if others_fn else [], walls=walls)
        if r:
            closest = min(closest, math.dist(walker.position, r.position))
    return closest


def still_robot(x, y):
    return lambda t: Agent((x, y), (0.0, 0.0), ROBOT_RADIUS)


def test_walks_the_route_at_its_speed_and_completes():
    walker = Walker([(0, 0, 0), (5, 0, 0), (5, 3, 0)], 1.2)
    run(walker, 4.0)
    assert not walker.completed
    run(walker, 6.0, t0=4.0)
    assert walker.completed
    assert walker.position == pytest.approx((5, 3), abs=0.31)
    assert 7.5 < walker.walked_m < 8.5


def test_waits_at_a_point():
    walker = Walker([(0, 0, 0), (2, 0, 3.0), (4, 0, 0)], 1.0)
    run(walker, 3.5)                       # arrives at ~2.5 s, then stands for 3 s
    assert walker.position[0] == pytest.approx(2.0, abs=0.35) and math.hypot(*walker.velocity) < 0.1
    run(walker, 1.5, t0=3.5)
    assert walker.position[0] == pytest.approx(2.0, abs=0.35)
    run(walker, 5.0, t0=5.0)
    assert walker.completed


def test_goes_around_a_robot_standing_on_the_route_passing_it_on_the_left():
    walker = Walker([(0, 0, 0), (8, 0, 0)], 1.2)
    ys = []
    closest = math.inf
    for i in range(1200):
        t = i * DT
        walker.step(t, DT, robot=Agent((4, 0), (0, 0), ROBOT_RADIUS))
        ys.append(walker.position[1])
        closest = min(closest, math.dist(walker.position, (4, 0)))
    assert walker.completed
    assert closest > ROBOT_RADIUS + 0.23 + 0.2            # keeps a gap, does not brush the robot
    assert min(ys) < -0.4                                  # stepped to its right (heading +x: right is -y)


def test_head_on_people_pass_each_other():
    a = Walker([(0, 0, 0), (10, 0, 0)], 1.2)
    b = Walker([(10, 0, 0), (0, 0, 0)], 1.2)
    closest = math.inf
    for i in range(1500):
        t = i * DT
        pa, pb = (Agent(a.position, a.velocity, 0.23),), (Agent(b.position, b.velocity, 0.23),)
        a.step(t, DT, others=list(pb))
        b.step(t, DT, others=list(pa))
        closest = min(closest, math.dist(a.position, b.position))
    assert a.completed and b.completed
    assert closest > 0.46 + 0.1


def test_reacts_early_to_an_oncoming_robot():
    walker = Walker([(0, 0, 0), (10, 0, 0)], 1.2)
    robot = lambda t: Agent((8 - 0.4 * t, 0.0), (-0.4, 0.0), ROBOT_RADIUS)   # noqa: E731
    lateral_at = None
    for i in range(400):
        t = i * DT
        walker.step(t, DT, robot=robot(t))
        if lateral_at is None and abs(walker.position[1]) > 0.1:
            lateral_at = math.dist(walker.position, robot(t).position)
    assert lateral_at is not None and lateral_at > 2.0     # already veering more than 2 m away


def test_rude_walker_ignores_the_robot():
    walker = Walker([(0, 0, 0), (8, 0, 0)], 1.2, react_to_robot=False)
    closest = run(walker, 6.0, robot=still_robot(4, 0))
    assert closest < 0.05


def test_crossing_person_passes_behind_a_robot_that_waits():
    # The robot stands at the origin facing +x; a person crosses 1.5 m ahead of it from its right to its left.
    walker = Walker([(1.5, -4, 0), (1.5, 4, 0)], 1.2)
    closest = run(walker, 10.0, robot=still_robot(0, 0))
    assert walker.completed and closest > 1.3


def test_walls_keep_the_walker_off_them():
    wall = [(x * 0.1, 0.6) for x in range(-20, 120)]
    walker = Walker([(0, 0.3, 0), (10, 0.3, 0)], 1.2)
    ys = []
    for i in range(1000):
        walker.step(i * DT, DT, walls=[w for w in wall if math.dist(w, walker.position) < 1.0])
        ys.append(walker.position[1])
    assert max(ys) < 0.6 - 0.23


def test_repulsion_never_pushes_a_walker_into_what_it_avoids():
    # Walking along a wall at y = -0.6 towards a robot standing 0.15 m off its line, then turning away (north) past it:
    # the predicted closest approach lies beyond the robot, which must not drag the walker through it.
    wall = [(x * 0.1, -0.75) for x in range(-20, 80)]
    walker = Walker([(0, -0.4, 0), (3.0, -0.4, 0), (3.5, 4.0, 0)], 1.2)
    closest = math.inf
    for i in range(1500):
        t = i * DT
        walker.step(t, DT, robot=Agent((4.6, -0.25), (0, 0), ROBOT_RADIUS),
                    walls=[w for w in wall if math.dist(w, walker.position) < 1.0])
        closest = min(closest, math.dist(walker.position, (4.6, -0.25)))
    assert walker.completed and closest > ROBOT_RADIUS + 0.23


def test_someone_ahead_right_is_passed_on_their_left():
    # Turning north with a robot standing ahead and to the right: step left (away), not right (into it).
    walker = Walker([(0, 0, 0), (0.2, 4.0, 0)], 1.2)
    closest = run(walker, 6.0, robot=still_robot(0.6, 1.5))
    assert walker.completed and closest > ROBOT_RADIUS + 0.23 + 0.1
