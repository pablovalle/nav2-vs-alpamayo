"""Configured rates preserve acquisition stamps without duplicating states."""
import math
from types import SimpleNamespace
import numpy as np
import pytest
import yaml

from rcpt_common.fidelity import Fidelity, default_config_path
from rcpt_robot_interface.simulated_sensors import Sensors


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class DummyNode:
    def declare_parameter(self, name, value):
        return SimpleNamespace(value=value)

    def create_service(self, *args):
        return None

    def create_publisher(self, *args):
        return Publisher()


def make_profile(tmp_path, scan, imu, level='low', robot='go2'):
    data = yaml.safe_load(default_config_path().read_text())
    data['sampling'].update(scan_period_s=scan, imu_period_s=imu)
    config = tmp_path / 'fidelity.yaml'
    config.write_text(yaml.safe_dump(data))
    return Fidelity(config, level, robot=robot)


@pytest.mark.parametrize('scan,imu,clouds,inertial', [(.1, .01, 10, 99), (.04, .02, 25, 49), (.03, .03, 33, 32)])
def test_original_measurement_stamps_and_rates(tmp_path, scan, imu, clouds, inertial):
    profile = make_profile(tmp_path, scan, imu, level='low')
    sensor = Sensors(DummyNode(), lambda origin, rays, limit: np.full(len(rays), 3.), profile)
    q = np.array([0., 0., .32, 1., 0., 0., 0.])
    v = np.zeros(6)
    for i in range(1, 101):
        t = i * .01
        sensor.inertial(q, v, t)
        sensor.sample(q, t)
        list(sensor.due(t))
    assert len(sensor.cloud.messages) == clouds
    assert len(sensor.imu.messages) == inertial
    stamps = lambda messages: [m.header.stamp.sec + m.header.stamp.nanosec / 1e9 for m in messages]
    for values, period in ((stamps(sensor.cloud.messages), scan), (stamps(sensor.imu.messages), imu)):
        assert len(values) == len(set(values))
        assert min(np.diff(values)) >= period - .01000001
        assert abs(np.mean(np.diff(values)) - period) < .0005
    assert sensor.imu.messages[0].orientation_covariance[0] == -1.
    assert all(m.header.frame_id == 'base_link' for m in sensor.imu.messages)


def test_cannot_invent_sub_adapter_rate(tmp_path):
    with pytest.raises(ValueError, match='100 Hz'):
        make_profile(tmp_path, .1, .004)


def test_low_levels_tilted_floor_while_high_forbids_truth_projection(tmp_path):
    low_profile = make_profile(tmp_path, .1, .01, level='low', robot='go2')

    def floor(origin, rays, limit):
        return np.divide(-origin[2], rays[:, 2], out=np.full(len(rays), np.inf), where=rays[:, 2] < -1e-6)

    low_sensor = Sensors(DummyNode(), floor, low_profile)
    q = np.array([0., 0., .32, math.cos(.1 / 2), 0., math.sin(.1 / 2), 0.])
    low_sensor.sample(q, .1)
    published = list(low_sensor.due(.1))
    assert len(low_sensor.cloud.messages) == 1 and low_sensor.cloud.messages[0].width > 100
    assert len(published) == 1 and not np.isfinite(published[0][1]).any()
    assert low_sensor.ideal_projection and low_sensor.attitude_tf is not None
    assert low_sensor.owns_base_attitude and not low_sensor.owns_navigation_scans

    high_profile = make_profile(tmp_path, .1, .01, level='high', robot='go2')
    high_sensor = Sensors(DummyNode(), floor, high_profile)
    assert not high_sensor.ideal_projection and high_sensor.attitude_tf is None
    assert high_sensor.external_lio and high_sensor.owns_navigation_scans and high_sensor.owns_base_attitude
    assert high_sensor.localization_scan is None
