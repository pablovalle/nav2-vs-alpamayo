import math

from rcpt_robot_interface.yield_rule import Person, YieldGate, YieldParams, closest_approach, conflicts, path_from

STRAIGHT = [(0.0, 0.0), (10.0, 0.0)]       # the robot's plan: along +x from the origin
P = YieldParams()


def test_closest_approach_of_a_crosser():
    # Crossing +y at 1.2 m/s, reaching the robot's line 1.5 m ahead in 2 s, while the robot walks on at 0.37 m/s.
    person = Person(1, (1.5, -2.4), (0.0, 1.2), True)
    d, t = closest_approach(person, STRAIGHT, P)
    assert 1.8 <= t <= 2.4 and d < 1.0


def test_crossing_and_head_on_people_ahead_make_it_wait():
    crossing = Person(1, (1.5, -2.0), (0.0, 1.2), True)
    head_on = Person(2, (4.0, 0.1), (-1.2, 0.0), True)
    found = conflicts([crossing, head_on], (0.0, 0.0), 0.0, STRAIGHT, P)
    assert {c[0].id for c in found} == {1, 2}


def test_people_who_will_not_meet_it_are_ignored():
    behind = Person(1, (-1.0, 0.0), (1.4, 0.0), True)              # overtaking: their job to keep clear
    parallel = Person(2, (3.0, 2.0), (-1.2, 0.0), True)            # passing 2 m to the side
    passed = Person(3, (1.5, 1.5), (0.0, 1.2), True)               # crossed already, walking away
    standing = Person(4, (2.0, 0.0), (0.0, 0.0), False)            # an obstacle: Nav2 plans around it
    assert conflicts([behind, parallel, passed, standing], (0.0, 0.0), 0.0, STRAIGHT, P) == []


def test_path_from_skips_what_the_robot_has_passed():
    assert path_from([(0, 0), (1, 0), (2, 0), (3, 0)], (1.9, 0.1)) == [(1.9, 0.1), (3, 0)]


def test_gate_waits_while_conflicting_then_resumes_after_resume_s():
    gate = YieldGate()
    person = Person(1, (1.5, -2.0), (0.0, 1.2), True)
    assert gate.update(0.0, [person], (0, 0), 0.0, STRAIGHT).wait
    gone = Person(1, (1.5, 3.0), (0.0, 1.2), True)
    assert gate.update(0.5, [gone], (0, 0), 0.0, STRAIGHT).wait        # not yet resume_s since the last conflict
    d = gate.update(1.1, [gone], (0, 0), 0.0, STRAIGHT)
    assert not d.wait and d.reason == 'clear'


def test_gate_gives_up_after_max_wait():
    gate = YieldGate(YieldParams(max_wait_s=5.0))
    person = Person(1, (2.0, 0.0), (-0.3, 0.0), True)                 # creeping at the robot for ever
    assert gate.update(0.0, [person], (0, 0), 0.0, STRAIGHT).wait
    assert gate.update(4.9, [person], (0, 0), 0.0, STRAIGHT).wait
    d = gate.update(5.0, [person], (0, 0), 0.0, STRAIGHT)
    assert not d.wait and 'Nav2' in d.reason
    assert not gate.update(6.0, [person], (0, 0), 0.0, STRAIGHT).wait   # and does not start again at once


def test_excuse_me_once_when_the_person_it_waited_for_stops_in_front():
    gate = YieldGate()
    walking = Person(7, (3.0, 0.0), (-1.0, 0.0), True)
    d = gate.update(0.0, [walking], (0, 0), 0.0, STRAIGHT)
    assert d.wait and not d.excuse_me
    stopped = Person(7, (1.5, 0.1), (0.0, 0.0), True)
    assert gate.update(1.0, [stopped], (0, 0), 0.0, STRAIGHT).excuse_me
    assert not gate.update(1.2, [stopped], (0, 0), 0.0, STRAIGHT).excuse_me   # once
    # Someone it never waited for standing there: no "excuse me" (Nav2 plans around them).
    other = YieldGate()
    assert not other.update(0.0, [Person(9, (1.5, 0.0), (0.0, 0.0), False)], (0, 0), 0.0, STRAIGHT).excuse_me


def test_no_plan_no_wait():
    gate = YieldGate()
    assert not gate.update(0.0, [Person(1, (1.5, -2.0), (0.0, 1.2), True)], (0, 0), 0.0, []).wait


def test_heading_matters_for_what_is_ahead():
    person = Person(1, (-3.0, 0.0), (1.2, 0.0), True)
    back = [(0.0, 0.0), (-10.0, 0.0)]
    assert conflicts([person], (0.0, 0.0), math.pi, back, P)            # facing -x it is ahead and head-on
    assert not conflicts([person], (0.0, 0.0), 0.0, back, P)            # facing +x it is behind


def test_people_moving_away_ahead_are_left_alone():
    # Just ahead and walking on faster than the robot: closest now, so no reason to stop.
    ahead = Person(1, (0.8, 0.3), (0.9, 0.0), True)
    assert conflicts([ahead], (0.0, 0.0), 0.0, STRAIGHT, P) == []
    # Ahead and slower than the robot: it would close in, so it waits (and follows).
    slow = Person(2, (1.2, 0.0), (0.1, 0.0), True)
    assert conflicts([slow], (0.0, 0.0), 0.0, STRAIGHT, P)
