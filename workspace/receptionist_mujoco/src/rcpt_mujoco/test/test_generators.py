from types import ModuleType
import math
import sys

import pytest

from rcpt_common.floor_map import FloorMap
from rcpt_mujoco.generators import generate_suite


def catalog(_site):
    names = ('a', 'b', 'c', 'd')
    floor = FloorMap(grid=['....'], resolution_m=1.0, start='a', places={name: (i, 0) for i, name in enumerate(names)},
                     aliases={**{name: name for name in names}, 'entrance': 'a'},
                     poses={name: (float(i), 0.0, 0.0) for i, name in enumerate(names)},
                     names={'b': {'en': 'the library'}})
    return floor, names


def settings(generator, count, **options):
    return {'generator': generator, 'map': 'test', 'count': count, 'seed': 42, 'options': options}


def route_pairs(suite):
    return [(case['start']['place'], case['oracle']['goal']['place']) for case in suite['cases']]


def test_random_is_seeded_and_can_repeat_pairs():
    request = settings('random', 13)
    suite, resolved = generate_suite(request, catalog)
    repeat, _ = generate_suite(request, catalog)
    assert suite == repeat and len(resolved) == 13
    assert all(start != goal for start, goal in route_pairs(suite))
    assert len(set(route_pairs(suite))) < 13   # four points provide 12 non-self pairs


def test_coverage_reaches_every_point_in_both_roles_before_repeating():
    suite, _ = generate_suite(settings('coverage', 13), catalog)
    pairs = route_pairs(suite)
    assert len(set(pairs[:12])) == 12
    assert len({start for start, _ in pairs[:4]}) == 4
    assert len({goal for _, goal in pairs[:4]}) == 4
    assert pairs[12] == pairs[0]


def test_coverage_covers_remaining_starts_with_one_allowed_goal():
    def restricted_catalog(site):
        floor, _ = catalog(site)
        return floor, ('b',)

    request = settings('coverage', 3, goals=['b'], starts=['entrance', 'b', 'c', 'd'],
                       objects=[{'x_m': 1.3, 'y_m': 1.5, 'radius_m': 0.23}],
                       oracle={'max_arrival_s': 30})
    suite, resolved = generate_suite(request, restricted_catalog)
    assert set(route_pairs(suite)) == {('a', 'b'), ('c', 'b'), ('d', 'b')}
    assert all(case.instruction == 'Take me to the library.' for case in resolved)
    assert all(len(case.objects) == 1 and case.max_arrival_s == 30 for case in resolved)


def test_deadline_uses_route_around_walls():
    def blocked_catalog(site):
        floor, _ = catalog(site)
        floor.grid = ['.....', '..#..', '.....']
        floor.places.update(a=(1, 1), b=(3, 1))
        floor.poses.update(a=(1.5, 1.5, 0.0), b=(3.5, 1.5, 0.0))
        return floor, ('b',)

    request = settings('coverage', 1, starts=['a'], goals=['b'],
                       timing={'reference_speed_mps': 0.5, 'slack_factor': 1, 'overhead_s': 1})
    _, (case,) = generate_suite(request, blocked_catalog)
    assert case.estimated_route_m == 4.0
    assert case.max_arrival_s == 9.0


def test_route_estimate_falls_back_to_straight_line():
    def disconnected_catalog(site):
        floor, _ = catalog(site)
        floor.grid = ['.#..']
        return floor, ('c',)

    request = settings('random', 1, starts=['a'], goals=['c'])
    _, (case,) = generate_suite(request, disconnected_catalog)
    assert case.estimated_route_m == 2.0
    assert case.max_arrival_s == 16.0


def test_generated_deadline_respects_configured_minimum():
    request = settings('coverage', 1, starts=['a'], goals=['b'], oracle={'min_arrival_s': 30})
    _, (case,) = generate_suite(request, catalog)
    assert case.min_arrival_s == 30.0
    assert case.max_arrival_s == 49.0


def crossing_catalog(_site):
    floor = FloorMap(
        grid=['#' * 20] + ['#' + '.' * 18 + '#'] * 3 + ['#' * 20],
        resolution_m=1.0, start='a', places={'a': (2, 2), 'b': (16, 2)},
        aliases={'a': 'a', 'b': 'b'}, poses={'a': (2.5, 2.5, 0.0), 'b': (16.5, 2.5, 0.0)},
    )
    return floor, ('b',)


@pytest.mark.parametrize('generator', ['random', 'coverage'])
def test_seeded_generator_adds_spaced_textured_crossings_and_time_allowance(generator):
    request = settings(generator, 3, pedestrians={'count': 2})
    suite, cases = generate_suite(request, crossing_catalog)
    assert suite == generate_suite(request, crossing_catalog)[0]
    _, (baseline,) = generate_suite(settings(generator, 1), crossing_catalog)
    for case in cases:
        one, two = case.pedestrians
        assert one.id != two.id
        assert math.dist((one.trigger.x_m, one.trigger.y_m), (two.trigger.x_m, two.trigger.y_m)) >= 3
        for person in case.pedestrians:
            assert person.avatar == 'rocketbox-arjun-smart'
            before, arrived, paused, after = person.waypoints
            assert before.y_m < arrived.y_m < after.y_m or after.y_m < arrived.y_m < before.y_m
            assert (arrived.x_m, arrived.y_m) == (paused.x_m, paused.y_m)
            assert paused.time_s - arrived.time_s == pytest.approx(2.3)
            assert math.dist(case.start[:2], (person.trigger.x_m, person.trigger.y_m)) > person.trigger.radius_m
        assert case.max_arrival_s >= baseline.max_arrival_s + 9


def test_zero_crossings_retains_existing_cases():
    request = settings('coverage', 4)
    with_zero = settings('coverage', 4, pedestrians={'count': 0})
    assert generate_suite(request, catalog) == generate_suite(with_zero, catalog)


def test_crossings_report_impossible_counts_and_unknown_avatars():
    with pytest.raises(ValueError, match='space for 20 pedestrian crossing'):
        generate_suite(settings('random', 1, pedestrians={'count': 20}), crossing_catalog)
    with pytest.raises(ValueError, match='unknown avatar'):
        generate_suite(settings('coverage', 1, pedestrians={'avatar': 'unregistered'}), crossing_catalog)


def test_coverage_spreads_ranged_counts_and_allows_empty_scenes():
    request = settings('coverage', 12, pedestrians={'count': {'min': 0, 'max': 5},
                                                    'behaviors': ['static_bystander']})
    _, cases = generate_suite(request, crossing_catalog)
    assert sorted(len(case.pedestrians) for case in cases) == [count for count in range(6) for _ in range(2)]
    for case in cases:
        assert not case.required_pedestrian_completions
        assert all(person.pose is not None for person in case.pedestrians)


@pytest.mark.parametrize('generator', ['random', 'coverage'])
def test_generates_typed_furniture_and_non_crossing_pedestrians(generator):
    request = settings(generator, 6, pedestrians={'count': {'min': 1, 'max': 2},
                                                 'behaviors': ['background_walker', 'alongside']},
                       objects={'count': 1, 'types': ['chair'], 'placement': 'near_route'})
    suite, cases = generate_suite(request, crossing_catalog)
    assert suite == generate_suite(request, crossing_catalog)[0]
    for case in cases:
        assert case.objects[0].type == 'chair' and case.objects[0].width_m == pytest.approx(0.48)
        assert 1 <= len(case.pedestrians) <= 2
        assert not case.required_pedestrian_completions
        for person in case.pedestrians:
            assert len(person.waypoints) == 2
            assert (person.follow is not None) == (person.behavior == 'alongside')


def test_custom_generator_uses_the_same_case_validation(monkeypatch):
    module = ModuleType('custom_escort')

    def generate(context):
        yield {'id': 'custom', 'map': context.map_name,
               'start': {'x_m': 0.5, 'y_m': 0, 'yaw_deg': 0},
               'instruction': 'Please escort me to the library.',
               'oracle': {'goal': {'place': context.options['goal']},
                          'xy_tolerance_m': 0.6, 'min_arrival_s': 0}}

    module.generate = generate
    monkeypatch.setitem(sys.modules, module.__name__, module)
    suite, resolved = generate_suite(settings('custom_escort:generate', 1, goal='b'), catalog)
    assert suite['cases'][0]['id'] == 'custom' and resolved[0].start == (0.5, 0.0, 0.0)
    with pytest.raises(ValueError, match=r"case 'custom'\.oracle\.goal\.place"):
        generate_suite(settings('custom_escort:generate', 1, goal='unknown'), catalog)
    with pytest.raises(ValueError, match=r'produced 1 cases, expected 2'):
        generate_suite(settings('custom_escort:generate', 2, goal='b'), catalog)
