"""Quantitative tests of centralized Low/High Fidelity models, independent of either simulator."""
import math
from pathlib import Path
import random
import numpy as np
import pytest

from rcpt_common.fidelity import FIDELITY_LEVELS, Fidelity, default_config_path, resolve_fidelity
from rcpt_common.sensor_errors import DeliveryQueue, ImuErrors, perturb_ranges
from rcpt_common.simulation_sensors import Lidar, Mid360Lidar

CONFIG = default_config_path()


@pytest.mark.parametrize('robot,expected_backend', [('g1', 'rko_slam'), ('go2', 'point_lio_amcl')])
@pytest.mark.parametrize('level', ['low', 'high'])
def test_common_levels_and_explicit_truth_boundary(robot, expected_backend, level):
    f = Fidelity(CONFIG, level, robot=robot)
    assert f.robot == robot
    assert f.level == level
    assert f.mode == ('ground_truth' if level == 'low' else 'sensor_based')
    assert f.backend == (None if level == 'low' else expected_backend)
    assert f.name == ('ideal' if level == 'low' else 'reference')
    assert all('lidar.' + key in f.metadata['provenance'] for key in f.lidar)
    assert all('imu.errors.' + key in f.metadata['provenance'] for key in f.imu['errors'])
    if robot == 'g1':
        assert 'Unitree RL Gym' in f.metadata['locomotion_policy']
        assert 'WALK' not in f.metadata['locomotion_policy']
    else:
        assert 'Walk' in f.metadata['locomotion_policy']


def test_retired_modes_and_invalid_combinations_are_rejected():
    from rcpt_common.fidelity import BACKENDS, HIGH_BACKEND
    assert FIDELITY_LEVELS == ('legacy', 'low', 'high')
    assert BACKENDS == ('rko_slam', 'point_lio_amcl')
    assert HIGH_BACKEND == {'g1': 'rko_slam', 'go2': 'point_lio_amcl'}
    assert 'rko_amcl' not in BACKENDS
    assert resolve_fidelity('legacy', 'planar') == ('legacy', 'legacy', None)
    assert resolve_fidelity('low', 'g1') == ('low', 'ground_truth', None)
    assert resolve_fidelity('low', 'go2') == ('low', 'ground_truth', None)
    assert resolve_fidelity('high', 'g1') == ('high', 'sensor_based', 'rko_slam')
    assert resolve_fidelity('high', 'go2') == ('high', 'sensor_based', 'point_lio_amcl')
    with pytest.raises(ValueError):
        resolve_fidelity('low', 'planar')
    with pytest.raises(ValueError):
        resolve_fidelity('high', 'planar')
    with pytest.raises(ValueError):
        resolve_fidelity('legacy', 'go2', localization_mode='ground_truth_degraded')
    with pytest.raises(ValueError):
        resolve_fidelity('low', 'go2', localization_mode='sensor_based')
    with pytest.raises(ValueError):
        Fidelity(CONFIG, 'ground_truth_degraded', robot='go2')
    with pytest.raises(ValueError):
        Fidelity(CONFIG, 'high', seed=-1, robot='g1')


@pytest.mark.parametrize('cls', [Lidar, Mid360Lidar])
def test_sensor_error_profile_keeps_geometry_and_never_levels_using_truth(cls):
    a, b = cls(seed=7), cls(seed=7, range_std_m=.02, dropout=.02)
    seen = []

    def rays(origin, directions, limit):
        seen.append(directions.copy())
        return np.full(len(directions), 2.)

    a.sample([0, 0, a.nominal_height, 1, 0, 0, 0], rays)
    b.sample([0, 0, b.nominal_height, 1, 0, 0, 0], rays)
    assert np.array_equal(seen[0], seen[1])
    q = [30, -20, 1.5, math.cos(.7), 0, 0, math.sin(.7)]
    same = cls(seed=7)
    _, raw1 = cls(seed=7).sample([0, 0, a.nominal_height, 1, 0, 0, 0], rays)
    _, raw2 = same.sample(q, rays)
    assert np.array_equal(raw1, raw2)


def test_low_fidelity_has_zero_lidar_errors():
    for robot in ('g1', 'go2'):
        f = Fidelity(CONFIG, 'low', robot=robot)
        assert not any(v for k, v in f.lidar.items() if k != 'latency_distribution')


def test_metadata_is_reproducible_for_same_seed():
    for robot in ('g1', 'go2'):
        for level in ('low', 'high'):
            a = Fidelity(CONFIG, level, seed=42, robot=robot)
            b = Fidelity(CONFIG, level, seed=42, robot=robot)
            assert a.metadata == b.metadata


def test_go2_gaussian_range_error_and_return_loss_statistics():
    p = Fidelity(CONFIG, 'high', robot='go2').lidar
    ranges = perturb_ranges(np.full(200000, 2.), np.random.default_rng(42), p['noise_std_m'], 0., p['dropout'])
    valid = np.isfinite(ranges)
    errors = ranges[valid] - 2.
    assert abs(errors.mean()) < .0002
    assert errors.std() == pytest.approx(.018, rel=.02)
    assert 1 - valid.mean() == pytest.approx(.01, abs=.001)


def test_g1_distance_dependent_noise_uses_its_own_parameters():
    p = Fidelity(CONFIG, 'high', robot='g1').lidar
    for distance in (2., 5., 10.):
        ranges = perturb_ranges(
            np.full(100000, distance), np.random.default_rng(42),
            p['noise_std_m'], p['noise_per_m'], p['dropout'],
        )
        valid = np.isfinite(ranges)
        assert np.std(ranges[valid] - distance) == pytest.approx(
            p['noise_std_m'] + p['noise_per_m'] * distance, rel=.02
        )
        assert 1 - valid.mean() == pytest.approx(.02, abs=.001)


def test_delivery_delay_jitter_and_measurement_timestamps():
    q = DeliveryQueue(.067, .003, 'normal', random.Random(42))
    delays = []
    for i in range(5000):
        t = i * .1
        at = q.push(t, i)
        delays.append(at - t)
    assert np.mean(delays) == pytest.approx(.067, abs=.0002)
    assert np.std(delays) == pytest.approx(.003, rel=.03)
    items = list(q.due(501.))
    assert items[100] == (10., 100)

    a = DeliveryQueue(.05, .025, 'exponential', random.Random(3))
    r = random.Random(3)
    expected = .05 + r.expovariate(40.)
    assert a.push(0., 'scan') == expected
    b = DeliveryQueue(.05, .025, 'exponential', random.Random(42))
    r = random.Random(42)
    last = 0.
    for i in range(100):
        stamp = i * .1
        expected = max(stamp + .05 + r.expovariate(40.), last)
        assert b.push(stamp, i) == expected
        last = expected


def test_imu_errors_zero_scale_in_low_and_reproducible_in_high():
    cfg = Fidelity(CONFIG, 'high', robot='g1').imu['errors']
    low = ImuErrors(cfg, seed=7, scale=0.)
    g, a = low.measure([0.1, -0.2, 0.3], [0., 0., 9.81])
    np.testing.assert_allclose(g, [0.1, -0.2, 0.3])
    np.testing.assert_allclose(a, [0., 0., 9.81])
    h1 = ImuErrors(cfg, seed=7, scale=1.)
    h2 = ImuErrors(cfg, seed=7, scale=1.)
    np.testing.assert_array_equal(h1.gyro_bias, h2.gyro_bias)
    np.testing.assert_array_equal(h1.accel_bias, h2.accel_bias)


def test_error_settings_do_not_change_geometric_sampling_sequence():
    a = Lidar(seed=42)
    b = Lidar(seed=42, range_std_m=.018, dropout=.01, bias_std_m=.01)
    directions = []

    def rays(origin, rays, limit):
        directions.append(rays.copy())
        return np.full(len(rays), 2.)

    for _ in range(3):
        a.sample([0, 0, .32, 1, 0, 0, 0], rays)
        b.sample([0, 0, .32, 1, 0, 0, 0], rays)
        assert np.array_equal(directions[-2], directions[-1])
