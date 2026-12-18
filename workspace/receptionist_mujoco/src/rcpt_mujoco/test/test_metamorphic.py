import csv
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.metamorphic import StudySettings, calibrate, evaluate_pair, make_followup, read_path
from rcpt_mujoco.mr_geometry import PlacementMap, distance_to_path, resample
from rcpt_mujoco.suite import resolve_suite


@pytest.fixture
def source():
    folder = Path(__file__).resolve().parents[1] / 'config'
    floor = load_floor_map(folder / 'metamorphic_floor.yaml')
    raw = {'id': 'source-0001', 'map': 'metamorphic', 'start': {'place': 'reception'},
           'instruction': 'Take me to the toilets.',
           'oracle': {'goal': {'place': 'toilets'}, 'xy_tolerance_m': 0.6, 'min_arrival_s': 0}}
    case, = resolve_suite({'cases': [raw]}, lambda _: floor)
    return floor, raw, case


def test_equivalent_and_exclusion_requests(source):
    floor, raw, case = source
    paraphrase, _ = make_followup('MR1', raw, case, floor, 'toilets')
    assert paraphrase['instruction'] == 'Could you walk me to the restroom, please?'
    assert paraphrase['oracle'] == raw['oracle']
    follow, _ = make_followup('MR4', raw, case, floor, 'toilets')
    new, = resolve_suite({'cases': [follow]}, lambda _: floor)
    assert new.goal is None and new.forbidden_destination == 'toilets'
    assert 'except the toilets' in new.instruction
    follow['oracle']['goal'] = {'place': 'restroom'}
    with pytest.raises(ValueError, match='also the forbidden goal'):
        resolve_suite({'cases': [follow]}, lambda _: floor)


def test_off_path_and_blocking_obstacles_preserve_case(source):
    floor, raw, case = source
    placement = PlacementMap.load(SimpleNamespace(nav_map=None), floor)
    path = resample([case.start[:2], case.goal[:2]])
    settings = StudySettings()
    for relation in ('MR2', 'MR3'):
        follow, obstacle = make_followup(relation, raw, case, floor, 'toilets', path, placement, settings)
        assert follow['oracle'] == raw['oracle'] and follow['start'] == raw['start']
        assert follow['objects'] == [obstacle] and 'objects' not in raw
        amount = distance_to_path([(obstacle['x_m'], obstacle['y_m'])], path)[0]
        clearance = settings.robot_radius_m + obstacle['radius_m']
        if relation == 'MR2':
            assert amount >= clearance + settings.off_path_buffer_m
        else:
            assert amount < clearance


def test_blocking_obstacle_can_change_path_without_changing_time(source):
    floor, _, _ = source
    baseline = {'arrival_sim_s': '5', 'status': 'PASS', 'validated_destination': 'toilets'}
    detour = resample([(0, 0), (1, 1), (3, 1), (4, 0)])
    source_path = resample([(0, 0), (4, 0)])
    settings = StudySettings()
    result = evaluate_pair(
        'MR3', baseline, baseline, floor=floor, source_goal='toilets', threshold={}, settings=settings,
        source_path=source_path, follow_path=detour,
        obstacle={'x_m': 2.0, 'y_m': 0.0, 'radius_m': settings.obstacle_radius_m},
    )
    assert result['verdict'] == 'PASS'
    assert result['arrival_delta_s'] == 0 and result['path_distance_m'] > 0.9


def test_exclusion_tracks_raw_intent_and_actual_dispatch(source):
    floor, _, _ = source
    fields = {'floor': floor, 'source_goal': 'toilets', 'threshold': {}, 'settings': StudySettings()}
    stopped = {'status': 'PASS', 'nlu_action': 'escort', 'nlu_destination': 'restroom',
               'validated_action': 'unclear', 'dispatched_destinations': '[]', 'motion_outcome': 'no_escort'}
    ok = evaluate_pair('MR4', {}, stopped, **fields)
    assert ok['verdict'] == 'PASS' and ok['forbidden_intent']
    bad = evaluate_pair('MR4', {}, {**stopped, 'dispatched_destinations': '["toilets"]'}, **fields)
    assert bad['verdict'] == 'VIOLATION'


def test_similarity_bounds_come_from_controls(source):
    floor, _, _ = source
    settings = StudySettings()
    calibrated = calibrate([(0.3, -1.5), (0.2, 0.5)], settings)
    assert calibrated == pytest.approx({'control_pairs': 2, 'path_tolerance_m': 0.36, 'time_tolerance_s': 1.8})
    source = {'status': 'PASS', 'arrival_sim_s': '10', 'validated_destination': 'toilets'}
    path = resample([(0, 0), (1, 0)])
    result = evaluate_pair('MR1', source, {**source, 'arrival_sim_s': '12'}, source_path=path, follow_path=path,
                           floor=floor, source_goal='toilets', threshold=calibrated, settings=settings)
    assert result['verdict'] == 'VIOLATION' and result['arrival_delta_s'] == 2


def test_recorded_path_is_trimmed_to_escort(tmp_path):
    trace = tmp_path / 'path.csv'
    with trace.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('sim_time_s', 'x_m', 'y_m', 'yaw_rad'))
        writer.writerows([(0, -1, 0, 0), (1, 0, 0, 0), (3, 2, 0, 0), (4, 3, 0, 0)])
    points = read_path(tmp_path, {'trajectory_path': trace.name, 'escort_started_sim_s': '1.5',
                                 'escort_finished_sim_s': '2.5'})
    assert np.allclose(points[0], [0.5, 0]) and np.allclose(points[-1], [1.5, 0])
