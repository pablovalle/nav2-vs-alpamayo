"""LiDAR-inertial odometry for Nav2: utlidar_relay (the G1's /utlidar/* topics -> the odometry's input on the PC clock),
RKO-LIO (default, MIT) or FAST-LIO (lio:=fastlio, GPL-2.0) on the MID-360 (+ its IMU), lio_odom (the IMU pose -> 2D
odom -> base_footprint and /odom) and pointcloud_to_laserscan (the odometry's de-skewed body-frame cloud -> /scan, and
/scan_front: the same within +-40 deg ahead, which Nav2's global costmap marks from farther away), and leg_odom
(the G1's own body-frame velocity, /odommodestate -> /leg_odom; not fused yet).
Both odometries use FAST-LIO's frames (camera_init -> body = the IMU). relay:=false when replaying a converted bag
(RKO-LIO: eval/lio/to_pc2_bag.py's /lidar/*; FAST-LIO: eval/lio/convert_bag.py's /livox/*)."""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# per odometry: relay output, input/odometry/cloud topics; level = the raw PointCloud2 lio_odom's auto-level reads
# ('' = none: FAST-LIO's relay output is a CustomMsg)
LIO = {
    'rko': {'output': 'plain', 'odom': '/rko_lio/odom', 'cloud': '/rko_lio/deskewed_scan', 'imu': '/lidar/imu',
            'level': '/lidar/points'},
    'fastlio': {'output': 'custom', 'odom': '/Odometry', 'cloud': '/cloud_registered_body', 'imu': '/livox/imu', 'level': ''},
}
FRONT_HALF_ANGLE = 0.698  # 40 deg


def _scan_params(lio_params: str) -> dict:
    with open(lio_params) as f:
        return dict(yaml.safe_load(f)['cloud_to_scan']['ros__parameters'])


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    lio = arg('lio')
    if lio not in LIO:
        raise RuntimeError(f'lio must be one of {sorted(LIO)}, not {lio!r}')
    cfg = LIO[lio]
    sim_time = {'use_sim_time': arg('use_sim_time').lower() == 'true'}
    lio_params = arg('lio_params')
    actions = []
    if arg('relay').lower() == 'true':
        actions.append(Node(package='rcpt_robot_interface', executable='utlidar_relay_node', name='utlidar_relay',
                            output='screen', parameters=[{'output': cfg['output']}, sim_time]))
    if lio == 'rko':
        # respawn: a crash restarts it at its origin, which lio_odom stitches like a reset (config resets on
        # registration errors; this covers anything else)
        actions.append(Node(package='rko_lio', executable='online_node', name='rko_lio', output='screen',
                            parameters=[arg('rko_config'), sim_time], respawn=True, respawn_delay=1.0))
    else:
        actions.append(Node(package='fast_lio', executable='fastlio_mapping', name='laser_mapping', output='screen',
                            parameters=[arg('fastlio_config'), sim_time]))
    imu_topic = arg('imu_topic') or cfg['imu']
    actions += [
        Node(package='rcpt_robot_interface', executable='lio_odom_node', name='lio_odom', output='screen',
             parameters=[lio_params, {'lio_topic': cfg['odom'], 'imu_topic': imu_topic, 'cloud_topic': cfg['level']},
                         sim_time]),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node', name='cloud_to_scan',
             output='screen', parameters=[lio_params, sim_time],
             remappings=[('cloud_in', cfg['cloud']), ('scan', '/scan')]),
        # same height band and settings, ahead only (nav2_g1.yaml: scan_front)
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node', name='cloud_to_scan_front',
             output='screen', parameters=[{**_scan_params(lio_params), 'angle_min': -FRONT_HALF_ANGLE,
                                           'angle_max': FRONT_HALF_ANGLE}, sim_time],
             remappings=[('cloud_in', cfg['cloud']), ('scan', '/scan_front')]),
    ]
    if arg('leg_odom').lower() == 'true':
        # the robot's own velocity estimate (/odommodestate) -> /leg_odom, for an odometry filter; nothing uses it yet
        actions.append(Node(package='rcpt_robot_interface', executable='leg_odom_node', name='leg_odom',
                            output='screen', parameters=[sim_time]))
    return actions


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rcpt_bringup'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('lio', default_value='rko',
                              description='rko (RKO-LIO, MIT) | fastlio (FAST-LIO, GPL-2.0)'),
        DeclareLaunchArgument('rko_config', default_value=os.path.join(config, 'rko_lio_mid360.yaml')),
        DeclareLaunchArgument('fastlio_config', default_value=os.path.join(config, 'fastlio_mid360.yaml')),
        DeclareLaunchArgument('lio_params', default_value=os.path.join(config, 'lio.yaml'),
                              description='lio_odom and cloud_to_scan parameters (mount pose, scan height band)'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='true when replaying a bag'),
        DeclareLaunchArgument('relay', default_value='true', description='false when the input comes from a bag'),
        DeclareLaunchArgument('imu_topic', default_value='',
                              description='override IMU topic for lio_odom GapBridge (empty uses LIO default)'),
        DeclareLaunchArgument('leg_odom', default_value='false',
                              description='leg_odom: /odommodestate -> /leg_odom (needs the unitree_go messages; off by '
                                          'default since 2026-11-24: ~0.4 Orin core in Python and nothing fuses it yet)'),
        OpaqueFunction(function=_setup),
    ])
