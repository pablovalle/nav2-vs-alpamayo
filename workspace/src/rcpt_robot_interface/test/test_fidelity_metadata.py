"""Provenance must expose actual IMU use and privileged Low Fidelity ideal projection."""
from types import SimpleNamespace
import numpy as np
import pytest
from rcpt_robot_interface.sim_fidelity import snapshot


@pytest.mark.parametrize('ideal,lio,backend,label,uses_imu', [
    (True, False, None, 'simulator truth', False),
    (False, True, 'rko_slam', 'RKO-LIO measured', True),
    (False, True, 'point_lio_amcl', 'Point-LIO measured', True),
])
def test_effective_projection_and_imu_are_not_mislabelled(ideal, lio, backend, label, uses_imu):
    model = SimpleNamespace(
        bias_m=0., frame='lidar', beams=720, mount=np.zeros(3), nominal_height=.32,
        min_height=.05, max_height=.5, localization_heights=(.05, 1.8),
    )
    errors = SimpleNamespace(scale=0. if ideal else 1., gyro_bias=np.zeros(3), accel_bias=np.zeros(3))
    sensors = SimpleNamespace(
        model=model, imu_config={}, imu_errors=errors, external_lio=lio, ideal_projection=ideal,
    )
    node = SimpleNamespace(
        fidelity=SimpleNamespace(metadata={}),
        sensors=sensors,
        localization_backend=backend,
    )
    result = snapshot(node)
    assert result['imu']['used_for_localization'] is uses_imu
    assert label in result['sensor_geometry']['projection']
