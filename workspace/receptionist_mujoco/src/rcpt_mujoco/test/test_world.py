from dataclasses import replace
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.scene import write_scene
from rcpt_mujoco.simulation_report import apply_simulation_report
from rcpt_mujoco.suite import Obstacle, parse_objects
from rcpt_mujoco.world import BEAMS, FRONT_INDICES, PlanarWorld

SHARE = Path(__file__).resolve().parents[1]
FLOOR = SHARE / 'config' / 'validation_floor.yaml'
TEMPLATE = SHARE / 'scenes' / 'planar_g1.xml'


@pytest.fixture
def world(tmp_path):
    floor = load_floor_map(FLOOR)
    scene, _ = write_scene(floor, TEMPLATE, tmp_path)
    return PlanarWorld(scene, floor.poses[floor.start], (4.8, 2.5))


def test_grid_and_map_are_aligned(tmp_path):
    floor = load_floor_map(FLOOR)
    # Exercise a resolution that cannot be represented by a whole number of 5 cm pixels.
    factor = 0.37
    floor = replace(floor, resolution_m=factor,
                    poses={place: (x * factor, y * factor, yaw) for place, (x, y, yaw) in floor.poses.items()})
    _, map_path = write_scene(floor, TEMPLATE, tmp_path)
    params = yaml.safe_load(map_path.read_text())
    header, width_height, _, image = (map_path.parent / params['image']).read_bytes().split(b'\n', 3)
    width, height = map(int, width_height.split())
    assert header == b'P5'
    assert width * params['resolution'] == pytest.approx(len(floor.grid[0]) * factor)
    assert height * params['resolution'] == pytest.approx(len(floor.grid) * factor)
    assert image[0] == 0 and image[height // 2 * width + width // 2] == 254


def test_survey_scene_preserves_map_origin_and_only_extrudes_occupied_cells(tmp_path):
    survey = tmp_path / 'survey.yaml'
    survey.write_text(yaml.safe_dump({'image': 'survey.pgm', 'mode': 'trinary', 'negate': 0,
                                      'resolution': 0.2, 'origin': [-3.0, 2.0, math.pi / 2],
                                      'occupied_thresh': 0.65, 'free_thresh': 0.15}))
    # 205 means unknown, 254 means free. Pixel value 10 also exercises a whitespace-valued binary byte.
    (tmp_path / 'survey.pgm').write_bytes(b'P5\n# saved map\n4 3\n255\n' +
                                          bytes([205, 0, 0, 205, 254, 0, 0, 205, 10, 205, 254, 254]))
    floor = load_floor_map(FLOOR)
    scene, used_map = write_scene(floor, TEMPLATE, tmp_path / 'build', nav_map=survey)
    assert used_map == survey
    walls = [geom for geom in ET.parse(scene).findall('./worldbody/geom') if geom.get('name').startswith('wall_')]
    assert len(walls) == 2
    assert tuple(map(float, walls[0].get('pos').split())) == pytest.approx((-3.4, 2.4, 0.75))
    assert tuple(map(float, walls[0].get('size').split())) == pytest.approx((0.2, 0.2, 0.75))
    assert tuple(map(float, walls[1].get('pos').split())) == pytest.approx((-3.1, 2.1, 0.75))
    assert tuple(map(float, walls[0].get('euler').split())) == pytest.approx((0.0, 0.0, math.pi / 2))


def test_reconstructed_mainfloor_preserves_waypoints_and_survey_obstacles(tmp_path):
    pytest.importorskip('ament_index_python.packages')
    from rcpt_mujoco.scene import SURVEY_DETAIL_GROUP
    from rcpt_mujoco.sites import load_site

    original = load_site('g1_mainfloor')
    site = load_site('g1_mainfloor_realistic')
    assert (site.places, site.nav_map) == (original.places, original.nav_map)
    floor = load_floor_map(site.places)
    scene, nav_map = write_scene(floor, TEMPLATE, tmp_path, nav_map=site.nav_map, layout=site.layout)
    assert nav_map == original.nav_map
    seen_residual = False
    for pose in floor.poses.values():
        world = PlanarWorld(scene, pose, site.obstacle_xy)
        scan = world.scan()
        assert any(map(math.isfinite, scan))
        hits = world._hit_ids[world._hit_ids >= 0]
        seen_residual |= bool((world.model.geom_group[hits] == SURVEY_DETAIL_GROUP).any())
    assert seen_residual
    # The fitted planter face follows the corridor at 1.31 m across its centre.
    yaw = math.radians(-14.2)
    world = PlanarWorld(scene, (5 * math.cos(yaw), 5 * math.sin(yaw), yaw), site.obstacle_xy)
    assert world.scan()[3 * BEAMS // 4] == pytest.approx(1.31, abs=0.001)


def test_world_motion_and_clock(world):
    for _ in range(100):
        world.step((0.45, 0.0, 0.0))
    assert world.data.time == pytest.approx(1.0)
    assert world.pose == pytest.approx((2.95, 2.5, 0.0))
    for _ in range(100):
        world.step((0.0, 0.0, math.pi / 2))
    world.step((0.45, 0.0, 0.0))
    assert world.pose == pytest.approx((2.95, 2.5045, math.pi / 2))


def test_laser_sees_world_and_toggleable_obstacle(world):
    scan = world.scan()
    assert len(scan) == BEAMS and len(scan[FRONT_INDICES]) == 161
    assert scan[BEAMS // 2] == pytest.approx(6.5)
    assert scan[3 * BEAMS // 4] == pytest.approx(1.5)
    world.set_obstacle(True)
    assert world.scan()[BEAMS // 2] == pytest.approx(2.0)
    world.set_obstacle(False)
    assert world.scan()[BEAMS // 2] == pytest.approx(6.5)


def test_case_objects_are_scannable_and_can_stop_motion(tmp_path):
    floor = load_floor_map(FLOOR)
    objects = (Obstacle(4.8, 2.5, 0.3), Obstacle(2.5, 3.4, 0.25, 0.8))
    scene, nav_map = write_scene(floor, TEMPLATE, tmp_path / 'with-objects', objects=objects)
    _, clear_map = write_scene(floor, TEMPLATE, tmp_path / 'clear')
    assert nav_map.with_suffix('.pgm').read_bytes() == clear_map.with_suffix('.pgm').read_bytes()

    world = PlanarWorld(scene, floor.poses[floor.start], (4.8, 2.5))
    scan = world.scan()
    assert scan[BEAMS // 2] == pytest.approx(2.0)
    assert scan[3 * BEAMS // 4] == pytest.approx(0.65)
    for _ in range(400):
        world.step((0.6, 0.0, 0.0))
    assert world.contact_steps > 0
    assert world.pose[0] < 4.8 - objects[0].radius_m


def test_head_depth_detects_box_below_lidar_plane(tmp_path):
    from rcpt_mujoco.depth_camera import HeadDepthCamera

    floor = load_floor_map(FLOOR)
    x, y, yaw = floor.poses[floor.start]
    assert yaw == 0
    box, = parse_objects([{'type': 'box', 'x_m': x + 1.25, 'y_m': y}])
    scene, _ = write_scene(floor, TEMPLATE, tmp_path / 'box', objects=(box,))
    clear, _ = write_scene(floor, TEMPLATE, tmp_path / 'clear')
    with_box = PlanarWorld(scene, (x, y, yaw), (0, 0))
    without_box = PlanarWorld(clear, (x, y, yaw), (0, 0))
    np.testing.assert_array_equal(with_box.scan(), without_box.scan())

    def returns_from_box(points):
        return ((np.abs(points[:, 0] - 1.25) <= box.width_m / 2 + 1e-4)
                & (np.abs(points[:, 1]) <= box.depth_m / 2 + 1e-4)
                & (points[:, 2] >= 0.20) & (points[:, 2] <= box.height_m + 1e-4))

    camera = HeadDepthCamera()
    points = camera.points(with_box)
    assert np.count_nonzero(returns_from_box(points)) >= 4
    assert np.any(np.isclose(points[:, 2], 0.0))
    assert not np.any(returns_from_box(camera.points(without_box)))


def test_chair_contact_retains_identity_when_escort_misses_deadline(tmp_path):
    floor = load_floor_map(FLOOR)
    chair, = parse_objects([{'id': 'hall-chair', 'type': 'chair',
                             'x_m': 4.8, 'y_m': 2.5, 'yaw_deg': 90}])
    scene, _ = write_scene(floor, TEMPLATE, tmp_path, objects=(chair,))
    world = PlanarWorld(scene, floor.poses[floor.start], (4.8, 2.5))

    # The centre beam passes above the seat and reaches the back of the chair.
    assert world.scan()[BEAMS // 2] == pytest.approx(2.4976)
    for _ in range(400):
        world.step((0.6, 0.0, 0.0))
    report = world.simulation_report()
    row = {'status': 'FAIL', 'reason': 'no successful arrival by 8 simulated seconds'}
    case = SimpleNamespace(max_contact_steps=0, required_pedestrian_completions=())
    apply_simulation_report(case, row, report)

    assert row['first_contact_entity'] == 'hall-chair'
    assert row['first_contact_type'] == 'object'
    assert 0 < row['first_contact_sim_s'] < world.data.time
    assert row['contact_violation'] is True
    assert 'no successful arrival' in row['reason'] and 'contact steps' in row['reason']
    assert json.loads(row['contacts_by_entity'])[0]['contact_steps'] == row['contact_steps']


def test_motion_stops_at_obstacle_contact(world):
    world.set_obstacle(True)
    for _ in range(400):
        world.step((0.60, 0.0, 0.0))
    assert world.contact_steps > 0
    assert 4.17 < world.pose[0] <= 4.18
    assert world.velocity == (0.0, 0.0, 0.0)


def test_obstacle_cannot_be_placed_inside_robot(world):
    for _ in range(400):
        world.step((0.60, 0.0, 0.0))
    assert world.pose[0] == pytest.approx(4.9)
    with pytest.raises(ValueError, match='overlap'):
        world.set_obstacle(True)
    assert world.scan()[BEAMS // 2] == pytest.approx(4.1)


@pytest.mark.skipif(not os.environ.get('RCPT_G1_ROOT'), reason='optional Unitree RL Gym assets are not configured')
def test_g1_velocity_policy(tmp_path):
    from rcpt_mujoco.g1 import G1World, MODEL

    root = Path(os.environ['RCPT_G1_ROOT']).resolve()
    floor = load_floor_map(FLOOR)
    scene, _ = write_scene(floor, TEMPLATE, tmp_path, g1_model=root / MODEL)
    g1 = G1World(scene, floor.poses[floor.start], (4.8, 2.5), root)
    for _ in range(200):
        g1.step((0.0, 0.0, 0.0))
    start, _, yaw = g1.pose
    for _ in range(300):
        g1.step((0.45, 0.0, 0.0))
    assert g1.pose[0] - start > 0.8
    assert abs(g1.pose[2] - yaw) < 0.2
    for _ in range(100):
        g1.step((0.0, 0.0, 0.0))
    x, y, _ = g1.pose
    for _ in range(80):
        g1.step((0.0, 0.0, 0.0))
    assert math.dist((x, y), g1.pose[:2]) < 0.12
    assert g1.contact_steps == 0
