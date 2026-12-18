"""Common ROS configuration and metadata reporting for Low and High Fidelity."""
from pathlib import Path
from rcpt_common.fidelity import Fidelity, default_config_path, resolve_fidelity


def configure(node, robot):
    """Resolve public fidelity (legacy|low|high) and load centralized fidelity.yaml."""
    fidelity_arg = node.declare_parameter('fidelity', 'legacy').value
    mode_arg = node.declare_parameter('localization_mode', 'legacy').value
    path = node.declare_parameter('fidelity_config', '').value
    seed = int(node.declare_parameter('sensor_seed', 0).value)

    level, mode, backend = resolve_fidelity(fidelity_arg, robot, localization_mode=mode_arg)
    node.fidelity_level = level
    node.localization_mode = mode
    node.localization_backend = backend

    if level == 'legacy':
        if path:
            raise ValueError('fidelity_config requires fidelity:=low or fidelity:=high')
        return None

    config_path = Path(path) if path else default_config_path()
    profile = Fidelity(config_path, level, seed=seed, robot=robot)
    node.get_logger().info(
        f'{robot} fidelity={profile.level} mode={profile.mode} '
        f'backend={profile.backend or "ground_truth"} ({profile.metadata["status"]})'
    )
    return profile


def snapshot(node):
    """Return realized per-run fidelity metadata for simulation.json."""
    if not node.fidelity:
        return None
    result = dict(node.fidelity.metadata)
    result['realized'] = {}
    if node.sensors:
        model = node.sensors.model
        result['imu'] = dict(
            config=node.sensors.imu_config,
            noise_scale=node.sensors.imu_errors.scale,
            gyro_bias_rad_s=node.sensors.imu_errors.gyro_bias.tolist(),
            accel_bias_mps2=node.sensors.imu_errors.accel_bias.tolist(),
            used_for_localization=node.sensors.external_lio,
            status=node.sensors.imu_config.get('status', 'assumed_noise_and_bias_not_physically_calibrated'),
        )
        result['realized']['lidar_bias_m'] = model.bias_m
        result['sensor_geometry'] = dict(
            frame=model.frame,
            beams=model.beams,
            mount_m=model.mount.tolist(),
            nominal_height_m=model.nominal_height,
            obstacle_height_band_m=[model.min_height, model.max_height],
            localization_height_band_m=list(model.localization_heights),
            projection=(
                'simulator truth height/tilt; explicitly privileged Low Fidelity baseline'
                if node.sensors.ideal_projection
                else (
                    'Point-LIO measured base attitude (no truth leveling)'
                    if getattr(node, 'localization_backend', None) == 'point_lio_amcl'
                    else 'RKO-LIO measured base attitude (no truth leveling)'
                )
            ),
        )
    return result
