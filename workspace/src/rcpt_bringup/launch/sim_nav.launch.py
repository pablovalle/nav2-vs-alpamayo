"""Escort test in simulation: a TurtleBot3 in a Gazebo world built from the floor-map grid, Nav2 localizing on a map
built from the same grid, and the text pipeline with robot:=nav2. Type "take me to 2.14" on /asr/typed."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from rcpt_bringup.floor_sim import write_sim_files
from rcpt_common.floor_map import load_floor_map


def _setup(context):
    map_file = LaunchConfiguration('map_file').perform(context)
    fm = load_floor_map(map_file)
    if fm.start not in fm.poses:
        raise RuntimeError(f'start place {fm.start!r} needs a pose to spawn the robot')
    x, y, yaw = fm.poses[fm.start]
    out = tempfile.mkdtemp(prefix='rcpt_sim_')
    paths = write_sim_files(fm, out)

    # Nav2's default params, with AMCL started at the spawn pose so no one has to click "2D Pose Estimate".
    # The grid world is long featureless corridors, where AMCL with the default odometry noise (alpha 0.2) lagged
    # ~1 m along the corridor and then jumped into a wall on a turn; the simulated odometry is near-perfect, so trust it.
    nav2_dir = get_package_share_directory('nav2_bringup')
    params = yaml.safe_load(open(os.path.join(nav2_dir, 'params', 'nav2_params.yaml')))
    params['amcl']['ros__parameters'].update(
        set_initial_pose=True, initial_pose={'x': x, 'y': y, 'z': 0.0, 'yaw': yaw},
        alpha1=0.05, alpha2=0.05, alpha3=0.05, alpha4=0.05, update_min_d=0.1, update_min_a=0.1)
    params_file = os.path.join(out, 'nav2_params.yaml')
    with open(params_file, 'w') as f:
        yaml.safe_dump(params, f)

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'tb3_simulation_launch.py')),
        launch_arguments={'world': str(paths['world']), 'map': str(paths['map']), 'params_file': params_file,
                          'headless': LaunchConfiguration('headless'), 'use_rviz': LaunchConfiguration('rviz'),
                          'x_pose': str(x), 'y_pose': str(y), 'yaw': str(yaw)}.items())
    pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('rcpt_bringup'), 'launch', 'pipeline.launch.py')),
        launch_arguments={'map_file': map_file, 'robot': 'nav2',
                          'nlu_backend': LaunchConfiguration('nlu_backend')}.items())
    return [sim, pipeline]


def generate_launch_description():
    share = get_package_share_directory('rcpt_bringup')
    tb3_models = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value=os.path.join(share, 'maps', 'example_floor.yaml')),
        DeclareLaunchArgument('nlu_backend', default_value='rule'),
        DeclareLaunchArgument('headless', default_value='True', description='False opens the Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='False'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH',
                               os.pathsep.join(filter(None, [os.environ.get('GAZEBO_MODEL_PATH'), tb3_models]))),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle'),
        OpaqueFunction(function=_setup),
    ])
