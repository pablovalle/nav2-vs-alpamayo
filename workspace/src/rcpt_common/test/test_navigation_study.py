import json
from types import SimpleNamespace

import numpy as np
import pytest

from rcpt_common.metamorphic import mr1_reverse, mr2_non_interfering, mr3_interfering, mr4_speed, mr5_multilingual
from rcpt_common.metamorphic.comparison import compare
from rcpt_common.metamorphic.executor import DEFAULT_CHECKS, _run_route, _run_trial
from rcpt_common.metamorphic.oracles import clearance, collisions, progression, smoothness
from rcpt_common.metamorphic.scenario import StudySettings, Trial


def test_generators_only_change_the_requested_input():
    base = {'id': 'A', 'start': {'place': 'start'}, 'instruction': 'Go to the lounge.',
            'oracle': {'goal': {'place': 'lounge'}}}
    reverse = mr1_reverse.generate(base, floor=SimpleNamespace(resolve=lambda name: name))
    assert reverse.case['start'] == {'place': 'start'}
    assert reverse.return_case['start'] == {'place': 'lounge'}
    assert reverse.return_case['oracle']['goal'] == {'place': 'start'}
    assert 'punto de salida' in reverse.return_case['instruction']

    class Placement:
        def obstacle(self, case, path, settings, *, on_path):
            return {'x_m': 1.0, 'y_m': 0.0 if on_path else 3.0, 'radius_m': 0.25}

    args = {'resolved': None, 'path': None, 'placement': Placement(), 'settings': StudySettings()}
    outside = mr2_non_interfering.generate(base, **args)
    blocking = mr3_interfering.generate(base, **args)
    faster = mr4_speed.generate(base, settings=args['settings'])
    assert outside.case['objects'][0]['y_m'] == 3.0
    assert blocking.case['objects'][0]['y_m'] == 0.0
    assert faster.case['instruction'] == base['instruction']
    assert faster.speed_mps == 0.55
    assert 'objects' not in base


def _leg(points, duration):
    times = np.linspace(0, duration, len(points))
    return {
        'trace': [{'time_s': t, 'pose': [*xy, 0.0]} for t, xy in zip(times, points)],
        'leg': {'escort_started_sim_s': 0, 'escort_finished_sim_s': duration, 'arrival_sim_s': duration},
    }


def test_path_reversal_time_and_actual_speed():
    points = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]
    starting = _leg(points, 8.0)
    tolerance = {'path_m': 0.1, 'time_s': 0.5}
    obstacle = {'x_m': 1.0, 'y_m': 0.0, 'radius_m': 0.25}
    detour = _leg([points[0], [0, 1], [2, 1], points[-1]], 10.0)
    assert compare('MR1', starting, _leg(points[::-1], 8.0), tolerance)['status'] == 'PASS'
    assert compare('MR2', starting, starting, tolerance)['status'] == 'PASS'
    assert compare('MR3', starting, detour, tolerance, obstacle)['status'] == 'PASS'
    same_time_detour = _leg([[0, 0], [0, 1], [2, 1], [2, 0]], 8.0)
    assert compare('MR3', starting, same_time_detour, tolerance, obstacle)['status'] == 'FAIL'
    assert compare('MR4', starting, _leg(points, 6.0), tolerance)['status'] == 'PASS'
    assert compare('MR4', starting, _leg(points, 8.0), tolerance)['status'] == 'FAIL'


def test_progress_does_not_bridge_yield_intervals():
    times = np.arange(11, dtype=float)
    distances = np.array([10, 9, 8, 8, 8, 8, 8, 8, 7, 6, 5], dtype=float)
    eligible = np.ones(11, dtype=bool)
    assert progression(times, distances, eligible, 2, 1)['status'] == 'FAIL'
    eligible[3:7] = False
    assert progression(times, distances, eligible, 2, 1)['status'] == 'PASS'


def test_oracles_use_surfaces_and_contact_pairs():
    rows = [{'time_s': 1.0, 'clearance_steps': [(1.0, {'shelf': {'distance_m': 0.02, 'part': 'arm'}})],
             'contacts': [('environment', 'floor', 'left_ankle_roll_link')]}]
    assert clearance(rows, [{'entity': 'shelf', 'min_m': 0.1}], 0)['status'] == 'FAIL'
    assert clearance(rows, [{'entity': 'missing', 'min_m': 0.1}], 0)['status'] == 'ERROR'
    assert collisions(rows, DEFAULT_CHECKS)['status'] == 'PASS'
    rows[0]['contacts'].append(('environment', 'floor', 'arm'))
    assert collisions(rows, DEFAULT_CHECKS)['status'] == 'FAIL'


def test_constant_velocity_has_zero_planar_jerk():
    times = np.linspace(0, 5, 501)
    xy = np.column_stack((0.3 * times, np.zeros(len(times))))
    result = smoothness(times, xy, np.ones(len(times), dtype=bool), DEFAULT_CHECKS)
    assert result['status'] == 'PASS'
    assert result['value'] < 1e-8



def test_video_interruption_preserves_trial_outputs(tmp_path):
    resolved = SimpleNamespace(id='route', objects=())

    def run(case, return_case, directory, speed, clearance_ids):
        replay = directory / 'replay'
        replay.mkdir()
        (replay / 'state.jsonl').write_text('recorded', encoding='utf-8')
        return {'status': 'PASS'}, [], []

    def interrupted_video(case, directory):
        assert (directory / 'result.json').is_file()
        raise KeyboardInterrupt

    simulator = SimpleNamespace(name='mujoco', resolve=lambda path: [resolved],
                                run=run, finish_video=interrupted_video)
    with pytest.raises(KeyboardInterrupt):
        _run_trial(simulator, tmp_path, Trial({'id': 'route'}), DEFAULT_CHECKS, None, 0.32)
    output = tmp_path / 'route'
    assert (output / 'replay' / 'state.jsonl').is_file()
    saved = json.loads((output / 'result.json').read_text())
    assert saved['runner'] == {'status': 'PASS', 'video_error': 'video rendering interrupted'}



def test_multilingual_prompts_keep_the_same_task():
    base = {'id': 'sala', 'instruction': 'Llévame a la sala de descanso.',
            'start': {'place': 'start'}, 'oracle': {'goal': {'place': 'lounge'}}}
    prompts = {'eu': 'Lagundu nazazu atseden gelara.', 'en': 'Take me to the lounge.'}
    variants = mr5_multilingual.generate(base, prompts=prompts)
    assert list(variants) == ['eu', 'en']
    for language, trial in variants.items():
        assert trial.case == {**base, 'id': f'sala-mr5-{language}', 'instruction': prompts[language]}
    assert base['instruction'] == 'Llévame a la sala de descanso.'
    with pytest.raises(ValueError, match='prompts.eu and prompts.en'):
        mr5_multilingual.generate(base, prompts={'eu': prompts['eu']})


def test_multilingual_route_runs_both_translations_and_reports_each_verdict(tmp_path, monkeypatch):
    seen = []
    base = {'id': 'sala', 'instruction': 'Llévame a la sala de descanso.'}

    def run_trial(simulator, root, trial, checks, placement, radius):
        case_id = trial.case['id']
        seen.append(case_id)
        (root / case_id).mkdir()
        run = _leg([[0, 0], [2, 0]], 8.0)
        goal = 'toilets' if case_id.endswith('-eu') else 'lounge'
        run['leg'].update(validated_action='escort', validated_destination=goal, oracles={})
        return {'legs': [run['leg']], 'trace': run['trace'], 'row': {'status': 'PASS'},
                'episode_collision': {'status': 'PASS'}}

    monkeypatch.setattr('rcpt_common.metamorphic.executor._run_trial', run_trial)
    results = _run_route(None, tmp_path, base, ['MR5'], StudySettings(calibration_repeats=1),
                         DEFAULT_CHECKS, None, None, {'eu': 'Lagundu nazazu.', 'en': 'Take me there.'})

    assert seen == ['sala', 'sala-control-1', 'sala-mr5-eu', 'sala-mr5-en']
    assert results['MR5']['status'] == 'FAIL'
    assert results['MR5']['source_language'] == 'es'
    assert results['MR5']['by_language']['eu']['status'] == 'FAIL'
    assert results['MR5']['by_language']['en']['status'] == 'PASS'
