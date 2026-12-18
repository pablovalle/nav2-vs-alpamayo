"""Configure Point-LIO (ROS 2 Humble) and its 2D scan/odometry adapter from fidelity.yaml.

The simulated Go2 rig uses the simulated base-centre IMU in base_link and nominal
L1 mount extrinsics. Instantaneous simulated XYZ scans carry zero per-point time
offsets (curvature = 0.0 ms) without fabricating synthetic timestamps, processed
by the patched Point-LIO ES-EKF via the algebraically equivalent 12x12 Woodbury
matrix inversion update.
"""
import atexit
import json
import math
from pathlib import Path
import shutil
import tempfile
import yaml

from launch_ros.actions import Node

from rcpt_common.fidelity import load_fidelity_config
from rcpt_common.simulation_sensors import Lidar

FRONT_HALF_ANGLE = 0.698  # 40 deg (matches lio.launch.py)


def configuration(robot, config_path=None):
    if robot != 'go2':
        raise ValueError(f'Point-LIO simulation rig is configured for go2 only, got {robot!r}')
    cfg, _, _ = load_fidelity_config(config_path)
    pl_cfg = cfg['point_lio']
    robot_cfg = cfg['robots'][robot]
    model = Lidar()
    angle = float(robot_cfg['lidar_mount_pitch_rad'])
    ca, sa = math.cos(angle), math.sin(angle)
    # Row-major 3x3 rotation matrix R_{base_link <- lidar} = RotY(lidar_mount_pitch_rad)
    extrinsic_R = [
        ca, 0.0, sa,
        0.0, 1.0, 0.0,
        -sa, 0.0, ca,
    ]
    extrinsic_T = [float(v) for v in model.mount]

    params = {
        'odom_only': bool(pl_cfg['odom_only']),
        'publish_tf': bool(pl_cfg['publish_tf']),
        'odom_header_frame_id': str(pl_cfg['odom_header_frame_id']),
        'odom_child_frame_id': str(pl_cfg['odom_child_frame_id']),
        'use_imu_as_input': bool(pl_cfg['use_imu_as_input']),
        'prop_at_freq_of_imu': bool(pl_cfg['prop_at_freq_of_imu']),
        'check_satu': bool(pl_cfg['check_satu']),
        'init_map_size': int(pl_cfg['init_map_size']),
        'point_filter_num': int(pl_cfg['point_filter_num']),
        'space_down_sample': bool(pl_cfg['space_down_sample']),
        'filter_size_surf': float(pl_cfg['filter_size_surf']),
        'filter_size_map': float(pl_cfg['filter_size_map']),
        'cube_side_length': float(pl_cfg['cube_side_length']),
        'runtime_pos_log_enable': bool(pl_cfg['runtime_pos_log_enable']),
        'common': {
            'lid_topic': str(pl_cfg['lidar_topic']),
            'imu_topic': str(pl_cfg['imu_topic']),
            'con_frame': bool(pl_cfg['con_frame']),
            'con_frame_num': int(pl_cfg['con_frame_num']),
            'cut_frame': bool(pl_cfg['cut_frame']),
            'cut_frame_time_interval': float(pl_cfg['cut_frame_time_interval']),
            'time_lag_imu_to_lidar': float(pl_cfg['time_lag_imu_to_lidar']),
        },
        'preprocess': {
            'lidar_type': int(pl_cfg['lidar_type']),
            'scan_line': int(pl_cfg['scan_line']),
            'timestamp_unit': int(pl_cfg['timestamp_unit']),
            'blind': float(pl_cfg['blind']),
        },
        'mapping': {
            'imu_en': bool(pl_cfg['imu_en']),
            'start_in_aggressive_motion': bool(pl_cfg['start_in_aggressive_motion']),
            'extrinsic_est_en': bool(pl_cfg['extrinsic_est_en']),
            'imu_time_inte': float(cfg['sampling']['imu_period_s']),
            'satu_acc': float(pl_cfg['satu_acc']),
            'satu_gyro': float(pl_cfg['satu_gyro']),
            'acc_norm': float(pl_cfg['acc_norm']),
            'lidar_meas_cov': float(pl_cfg['lidar_meas_cov']),
            'acc_cov_output': float(pl_cfg['acc_cov_output']),
            'gyr_cov_output': float(pl_cfg['gyr_cov_output']),
            'b_acc_cov': float(pl_cfg['b_acc_cov']),
            'b_gyr_cov': float(pl_cfg['b_gyr_cov']),
            'imu_meas_acc_cov': float(pl_cfg['imu_meas_acc_cov']),
            'imu_meas_omg_cov': float(pl_cfg['imu_meas_omg_cov']),
            'gyr_cov_input': float(pl_cfg['gyr_cov_input']),
            'acc_cov_input': float(pl_cfg['acc_cov_input']),
            'plane_thr': float(pl_cfg['plane_thr']),
            'match_s': float(pl_cfg['match_s']),
            'fov_degree': float(pl_cfg['fov_degree']),
            'det_range': float(pl_cfg['det_range']),
            'gravity_align': bool(pl_cfg['gravity_align']),
            'gravity': [float(v) for v in pl_cfg['gravity']],
            'gravity_init': [float(v) for v in pl_cfg['gravity_init']],
            'extrinsic_T': extrinsic_T,
            'extrinsic_R': extrinsic_R,
        },
        'odometry': {
            'publish_odometry_without_downsample': bool(pl_cfg['publish_odometry_without_downsample']),
        },
        'publish': {
            'path_en': bool(pl_cfg['path_en']),
            'scan_publish_en': bool(pl_cfg['scan_publish_en']),
            'scan_bodyframe_pub_en': bool(pl_cfg['scan_bodyframe_pub_en']),
        },
        'pcd_save': {
            'pcd_save_en': bool(pl_cfg['pcd_save_en']),
            'interval': int(pl_cfg['pcd_save_interval']),
        },
    }

    proj_cfg = pl_cfg['scan_projection']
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
    lio_params = dict(pl_cfg['adapter'])
    lio_params['imu_in_base'] = [0.0, 0.0, float(model.nominal_height), 0.0, 0.0, 0.0]
    lio_params['lio_topic'] = str(pl_cfg['odom_topic'])
    lio_params['imu_topic'] = str(pl_cfg['imu_topic'])
    lio_params['cloud_topic'] = ''

    adapter = {
        'lio_odom': {'ros__parameters': lio_params},
        'cloud_to_scan': {'ros__parameters': projection},
    }
    metadata = dict(
        robot=robot,
        rig='declared simulated L1 LiDAR and base-centre IMU',
        imu_mount_source=cfg['imu']['mount_source'],
        lidar_mount_source='rcpt_common.simulation_sensors; nominal model, not physical calibration',
        scan_model='instantaneous XYZ; zero per-point time offset (no synthetic timestamps)',
        point_lio_version=str(pl_cfg['version']),
        point_lio_patch=str(pl_cfg.get('patch_file', '')),
        parameter_source='centralized fidelity.yaml; Unitree L1 parameters',
        point_lio=params,
        adapter=adapter,
    )
    return params, adapter, metadata, str(pl_cfg['body_scan_topic'])


def odometry_nodes(robot, use_sim_time=True, output=None, config_path=None):
    params, adapter, metadata, body_scan_topic = configuration(robot, config_path=config_path)
    if output:
        folder = Path(output) / 'point_lio'
        folder.mkdir(parents=True, exist_ok=True)
    else:
        folder = Path(tempfile.mkdtemp(prefix='rcpt-pointlio-'))
        atexit.register(shutil.rmtree, folder, ignore_errors=True)
    pl_file = folder / 'point_lio.yaml'
    pl_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    adapter_file = folder / 'adapter.yaml'
    adapter_file.write_text(yaml.safe_dump(adapter))
    (folder / 'rig.json').write_text(json.dumps(metadata, indent=2) + '\n')

    model = Lidar()
    scan_params = dict(adapter['cloud_to_scan']['ros__parameters'], use_sim_time=use_sim_time)
    front_params = dict(scan_params, angle_min=-FRONT_HALF_ANGLE, angle_max=FRONT_HALF_ANGLE)
    local_params = dict(
        scan_params,
        min_height=float(model.localization_heights[0]),
        max_height=float(model.localization_heights[1]),
    )
    return [
        Node(
            package='point_lio',
            executable='pointlio_mapping',
            name='point_lio',
            output='screen',
            parameters=[str(pl_file), {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='rcpt_robot_interface',
            executable='lio_odom_node',
            name='lio_odom',
            output='screen',
            parameters=[str(adapter_file), {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='cloud_to_scan',
            output='screen',
            parameters=[scan_params],
            remappings=[('cloud_in', body_scan_topic), ('scan', '/scan')],
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='cloud_to_scan_front',
            output='screen',
            parameters=[front_params],
            remappings=[('cloud_in', body_scan_topic), ('scan', '/scan_front')],
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='cloud_to_localization_scan',
            output='screen',
            parameters=[local_params],
            remappings=[('cloud_in', body_scan_topic), ('scan', '/localization/scan')],
        ),
    ]
