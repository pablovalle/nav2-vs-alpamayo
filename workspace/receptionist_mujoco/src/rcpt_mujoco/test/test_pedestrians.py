from pathlib import Path

import pytest

from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.pedestrians import PEDESTRIAN_RADIUS_M
from rcpt_mujoco.scene import write_scene
from rcpt_mujoco.suite import parse_pedestrians
from rcpt_mujoco.world import BEAMS, PlanarWorld

SHARE = Path(__file__).resolve().parents[1]


def _world(tmp_path, waypoint_pairs, trigger=None):
    path = [{'time_s': seconds, 'x_m': x, 'y_m': y} for seconds, x, y in waypoint_pairs]
    people = parse_pedestrians([{'id': 'visitor', 'waypoints': path, 'trigger': trigger}])
    floor = load_floor_map(SHARE / 'config' / 'validation_floor.yaml')
    scene, _ = write_scene(floor, SHARE / 'scenes' / 'planar_g1.xml', tmp_path, pedestrians=people)
    return PlanarWorld(scene, floor.poses[floor.start], (4.8, 2.5), pedestrians=people)


def test_pedestrian_waits_crosses_scan_and_finishes_with_stationary_robot(tmp_path):
    world = _world(tmp_path, ((0, 4, 3.5), (1, 4, 2.5), (2, 4, 1.5)),
                   {'x_m': 2.8, 'y_m': 2.5, 'radius_m': 0.1})
    motion, = world.pedestrians
    for _ in range(15):
        world.step((0, 0, 0))
    assert motion.started_at is None
    assert world.scan()[BEAMS // 2] == pytest.approx(6.5)

    for _ in range(50):
        world.step((0.6, 0, 0))
    assert motion.started_at is not None
    while world.data.time + 1e-9 < motion.started_at + 1:
        world.step((0, 0, 0))
    assert world.data.mocap_pos[motion.body] == pytest.approx((4, 2.5, 0))
    assert world.scan()[BEAMS // 2] == pytest.approx(4 - world.pose[0] - PEDESTRIAN_RADIUS_M)
    assert world.pedestrians_completed == 0

    for _ in range(100):
        world.step((0, 0, 0))
    assert world.data.mocap_pos[motion.body] == pytest.approx((4, 1.5, 0))
    assert world.scan()[BEAMS // 2] == pytest.approx(9 - world.pose[0])
    assert world.pedestrians_completed == 1 and world.contact_steps == 0


def test_contact_is_counted_when_the_pedestrian_moves_into_a_stopped_robot(tmp_path):
    world = _world(tmp_path, ((0, 2.8, 3.5), (1, 2.8, 2.5)))
    initial = world.pose
    for _ in range(100):
        world.step((0, 0, 0))
    assert world.pose == initial
    assert world.pedestrians_completed == 1
    assert world.contact_steps > 0


def test_pedestrian_waypoint_times_must_increase():
    case = {'id': 'visitor', 'waypoints': [
        {'time_s': 0, 'x_m': 4, 'y_m': 3.5},
        {'time_s': 0, 'x_m': 4, 'y_m': 2.5},
    ]}
    with pytest.raises(ValueError, match='increasing times'):
        parse_pedestrians([case])


def test_static_person_and_alongside_lane_use_distinct_motion(tmp_path):
    floor = load_floor_map(SHARE / 'config' / 'validation_floor.yaml')
    people = parse_pedestrians([
        {'id': 'bystander', 'pose': {'x_m': 5.5, 'y_m': 1.5, 'yaw_deg': 90}},
        {'id': 'companion', 'behavior': 'alongside', 'follow': {'max_speed_mps': 0.5},
         'waypoints': [{'time_s': 0, 'x_m': 3.1, 'y_m': 3.3}, {'time_s': 6, 'x_m': 6.1, 'y_m': 3.3}]},
    ])
    scene, _ = write_scene(floor, SHARE / 'scenes' / 'planar_g1.xml', tmp_path, pedestrians=people)
    world = PlanarWorld(scene, floor.poses[floor.start], (4.8, 2.5), pedestrians=people)
    static, walking = (person.body for person in world.pedestrians)
    for _ in range(100):
        world.step((0, 0, 0))
    assert world.data.mocap_pos[walking] == pytest.approx((3.1, 3.3, 0))
    for _ in range(250):
        world.step((0.4, 0, 0))
    assert world.data.mocap_pos[walking] == pytest.approx((world.pose[0] - 0.004, 3.3, 0))
    assert world.data.mocap_pos[static] == pytest.approx((5.5, 1.5, 0))
    assert world.contact_steps == 0


def _walk_world(tmp_path, route, react=True):
    people = parse_pedestrians([{'id': 'walker', 'walk': {'route': route, 'speed_mps': 1.2, 'react_to_robot': react}}])
    floor = load_floor_map(SHARE / 'config' / 'validation_floor.yaml')
    scene, _ = write_scene(floor, SHARE / 'scenes' / 'planar_g1.xml', tmp_path, pedestrians=people)
    # The robot mid-room (x 1-9, y 1-4 m), so the walker's goal is clear of the walls.
    return PlanarWorld(scene, (5.0, 2.5, 0.0), (4.8, -5.0), pedestrians=people)


def test_walker_goes_around_the_standing_robot_and_is_scanned(tmp_path):
    world = _walk_world(tmp_path, [{'x_m': 8.5, 'y_m': 2.5}, {'x_m': 2.0, 'y_m': 2.5}])
    walker, = world.pedestrians
    seen = False
    for step in range(1500):
        world.step((0, 0, 0))
        if step == 100:   # 1 s in, walking at the robot from ahead
            seen = world.scan()[BEAMS // 2] < 3.5
    report = world.simulation_report()['pedestrians'][0]
    assert seen
    assert walker.completed and world.contact_steps == 0
    assert report['min_clearance_m'] > 0.15
    assert report['walked_m'] > 6.0


def test_rude_walker_walks_into_the_robot(tmp_path):
    world = _walk_world(tmp_path, [{'x_m': 8.5, 'y_m': 2.5}, {'x_m': 2.0, 'y_m': 2.5}], react=False)
    for _ in range(800):
        world.step((0, 0, 0))
    assert world.simulation_report()['pedestrians'][0]['min_clearance_m'] < 0
    assert world.contact_steps > 0


def test_walk_spec_parsing():
    walker, = parse_pedestrians([{'id': 'a', 'walk': {'route': [{'x_m': 0, 'y_m': 0}, {'x_m': 1, 'y_m': 0, 'wait_s': 2}]},
                                  'trigger': {'x_m': 0, 'y_m': 0, 'radius_m': 3}}])
    assert walker.moving and walker.walk.speed_mps == 1.2 and walker.walk.react_to_robot
    assert walker.walk.route[1].wait_s == 2 and walker.trigger.radius_m == 3
    with pytest.raises(ValueError):
        parse_pedestrians([{'id': 'a', 'walk': {'route': [{'x_m': 0, 'y_m': 0}]}}])
    with pytest.raises(ValueError):
        parse_pedestrians([{'id': 'a', 'walk': {'route': [{'x_m': 0, 'y_m': 0}, {'x_m': 1, 'y_m': 0}]},
                            'waypoints': [{'time_s': 0, 'x_m': 0, 'y_m': 0}, {'time_s': 1, 'x_m': 1, 'y_m': 0}]}])


def test_contacts_count_as_the_robots_only_while_it_moves(tmp_path):
    # A rude walker into a standing robot: contact, but not the robot's doing.
    world = _walk_world(tmp_path / 'standing', [{'x_m': 8.5, 'y_m': 2.5}, {'x_m': 2.0, 'y_m': 2.5}], react=False)
    for _ in range(800):
        world.step((0, 0, 0))
    report = world.simulation_report()
    assert report['contact_steps'] > 0 and report['moving_pedestrian_contact_steps'] == 0
    # The robot driving into a person standing in its way: the robot's doing.
    people = parse_pedestrians([{'id': 'still', 'pose': {'x_m': 6.0, 'y_m': 2.5}}])
    floor = load_floor_map(SHARE / 'config' / 'validation_floor.yaml')
    scene, _ = write_scene(floor, SHARE / 'scenes' / 'planar_g1.xml', tmp_path / 'moving', pedestrians=people)
    world = PlanarWorld(scene, (5.0, 2.5, 0.0), (4.8, -5.0), pedestrians=people)
    for _ in range(300):
        world.step((0.5, 0, 0))
    assert world.simulation_report()['moving_pedestrian_contact_steps'] > 0
