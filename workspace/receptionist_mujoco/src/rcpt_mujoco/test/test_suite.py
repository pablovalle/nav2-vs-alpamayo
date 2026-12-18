import json
import math

import pytest

from rcpt_common.floor_map import FloorMap
from rcpt_mujoco.suite import Obstacle, load_config, load_suite


@pytest.fixture
def suite(tmp_path):
    path = tmp_path / 'suite.json'
    case = {
        'id': 'alias-start',
        'map': 'test',
        'start': {'place': 'entry', 'yaw_deg': 180},
        'instruction': 'Take me to the restroom',
        'oracle': {
            'goal': {'place': 'restroom'},
            'xy_tolerance_m': 0.6,
            'min_arrival_s': 0,
            'max_arrival_s': 20,
        },
    }
    return path, case


def example_floor(_name):
    return FloorMap(grid=[], resolution_m=1.0, start='start', places={},
                    aliases={'entry': 'start', 'restroom': 'toilets'},
                    poses={'start': (2.0, 1.0, 0.0), 'toilets': (7.0, 1.0, 0.0)})


def test_named_and_coordinate_poses(suite):
    path, named = suite
    metric = {**named, 'id': 'metric-start', 'start': {'x_m': 2, 'y_m': 3, 'yaw_deg': -90}}
    path.write_text(json.dumps({'cases': [named, metric]}), encoding='utf-8')
    named, metric = load_suite(path, example_floor)
    assert named.start == (2.0, 1.0, math.pi)
    assert named.destination == 'toilets'
    assert named.goal == (7.0, 1.0, 0.0)
    assert metric.start == (2.0, 3.0, -math.pi / 2)
    assert named.objects == ()


def test_case_objects_resolve_independently(suite):
    path, case = suite
    clear = {**case, 'objects': []}
    blocked = {**case, 'id': 'two-objects', 'objects': [
        {'x_m': 4.3, 'y_m': 2.5, 'radius_m': 0.23},
        {'x_m': 6, 'y_m': 2.5, 'radius_m': 0.25, 'height_m': 1.1},
    ]}
    path.write_text(json.dumps({'cases': [clear, blocked]}), encoding='utf-8')
    clear, blocked = load_suite(path, example_floor)
    assert clear.objects == ()
    assert blocked.objects == (Obstacle(4.3, 2.5, 0.23), Obstacle(6.0, 2.5, 0.25, 1.1))


def test_reports_case_and_object_index_for_invalid_size(suite):
    path, case = suite
    case['objects'] = [{'x_m': 4.3, 'y_m': 2.5, 'radius_m': 0}]
    path.write_text(json.dumps({'cases': [case]}), encoding='utf-8')
    with pytest.raises(ValueError, match=r"case 'alias-start'\.objects\[0\]\.radius_m"):
        load_suite(path, example_floor)


def test_reports_case_and_field_for_inverted_time_window(suite):
    path, case = suite
    case['oracle']['min_arrival_s'] = 21
    path.write_text(json.dumps({'cases': [case]}), encoding='utf-8')
    with pytest.raises(ValueError, match=r"case 'alias-start'\.oracle\.max_arrival_s"):
        load_suite(path, example_floor)


def test_explicit_heading_oracle_needs_goal_heading(suite):
    path, case = suite
    case['oracle'].update(goal={'x_m': 7, 'y_m': 1}, yaw_tolerance_deg=10)
    path.write_text(json.dumps({'cases': [case]}), encoding='utf-8')
    with pytest.raises(ValueError, match=r'\.oracle\.goal\.yaw_deg'):
        load_suite(path, example_floor)


def test_video_policy_reports_invalid_configuration(tmp_path):
    path = tmp_path / 'config.json'
    path.write_text('{"video": true}', encoding='utf-8')
    with pytest.raises(ValueError, match=r'config\.video'):
        load_config(path)
