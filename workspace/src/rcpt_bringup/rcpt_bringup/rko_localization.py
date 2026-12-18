"""Configure RKO-LIO 0.4.2 and its 2D scan/odometry adapter from fidelity.yaml.

The simulated rig uses a base-centre IMU and nominal sensor mount extrinsics.
Instantaneous simulated XYZ scans deliberately disable deskew.
"""
import atexit
import json
import math
from pathlib import Path
import shutil
import tempfile
import yaml

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from rcpt_common.fidelity import load_fidelity_config
from rcpt_common.simulation_sensors import Mid360Lidar


def configuration(robot, config_path=None):
    if robot != 'g1':
        raise ValueError(f'RKO-LIO simulation rig is configured for g1 only, got {robot!r}')
    cfg, _, _ = load_fidelity_config(config_path)
    rko_cfg = cfg['rko_lio']
    robot_cfg = cfg['robots'][robot]
    model = Mid360Lidar()
    angle = float(robot_cfg['lidar_mount_pitch_rad'])

    rko = {
        k: v for k, v in rko_cfg.items()
        if k not in ('version', 'adapter', 'scan_projection')
    }
    rko['extrinsic_lidar2base_quat_xyzw_xyz'] = [
        0., math.sin(angle / 2.), 0., math.cos(angle / 2.), *map(float, model.mount),
    ]
    rko['max_range'] = float(model.range_max)

    proj_cfg = rko_cfg['scan_projection']
    projection = dict(
        target_frame=proj_cfg['target_frame'],
        transform_tolerance=float(proj_cfg['transform_tolerance']),
        min_height=float(model.min_height),
        max_height=float(model.max_height),
        angle_min=-math.pi,
        angle_max=math.pi,
        angle_increment=math.tau / model.beams,
        scan_time=float(cfg['sampling']['scan_period_s']),
        range_min=float(proj_cfg['range_min']),
        range_max=float(model.range_max),
        use_inf=bool(proj_cfg['use_inf']),
    )
    lio_params = dict(rko_cfg['adapter'])
    lio_params['imu_in_base'] = [0., 0., float(model.nominal_height), 0., 0., 0.]
    adapter = {
        'lio_odom': {'ros__parameters': lio_params},
        'cloud_to_scan': {'ros__parameters': projection},
    }
    metadata = dict(
        robot=robot,
        rig='declared simulated LiDAR and base-centre IMU',
        imu_mount_source=cfg['imu']['mount_source'],
        lidar_mount_source='rcpt_common.simulation_sensors; nominal model, not physical calibration',
        scan_model='instantaneous XYZ; deskew disabled',
        rko_version=f"ROS {rko_cfg['version']}",
        parameter_source='centralized fidelity.yaml; no per-route tuning',
        rko=rko,
        adapter=adapter,
    )
    return rko, adapter, metadata


def odometry_nodes(robot, use_sim_time=True, output=None, config_path=None):
    rko, adapter, metadata = configuration(robot, config_path=config_path)
    if output:
        folder = Path(output) / 'rko'
        folder.mkdir(parents=True, exist_ok=True)
    else:
        folder = Path(tempfile.mkdtemp(prefix='rcpt-rko-'))
        atexit.register(shutil.rmtree, folder, ignore_errors=True)
    rko_file = folder / 'rko.yaml'
    rko_file.write_text(yaml.safe_dump({'rko_lio': {'ros__parameters': rko}}))
    adapter_file = folder / 'adapter.yaml'
    adapter_file.write_text(yaml.safe_dump(adapter))
    (folder / 'rig.json').write_text(json.dumps(metadata, indent=2) + '\n')

    from .localization import _share
    share = _share()
    launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/lio.launch.py')),
        launch_arguments=dict(
            lio='rko',
            relay='false',
            leg_odom='false',
            use_sim_time=str(use_sim_time).lower(),
            imu_topic=rko['imu_topic'],
            rko_config=str(rko_file),
            lio_params=str(adapter_file),
        ).items(),
    )
    model = Mid360Lidar()
    local = dict(
        adapter['cloud_to_scan']['ros__parameters'],
        use_sim_time=use_sim_time,
        min_height=float(model.localization_heights[0]),
        max_height=float(model.localization_heights[1]),
    )
    return [
        launch,
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='cloud_to_localization_scan',
            output='screen',
            parameters=[local],
            remappings=[('cloud_in', rko['deskewed_scan_topic']), ('scan', '/localization/scan')],
        ),
    ]
