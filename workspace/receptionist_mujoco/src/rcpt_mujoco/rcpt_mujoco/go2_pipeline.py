"""Keep the shared pipeline and replace its tracker only for Go2."""

import json

from launch import LaunchDescription, LaunchDescriptionSource
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node


def configure_nav_params(params, *, static_footprint=False):
    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters'].pop('robot_radius', None)
    if static_footprint:
        footprint = json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        approach = params['collision_monitor']['ros__parameters']['Approach']
        approach.pop('footprint_topic', None)
        approach['points'] = [coordinate for vertex in footprint for coordinate in vertex]


def pipeline(context, share, site_file, **arguments):
    path = share / 'launch/pipeline.launch.py'
    original = PythonLaunchDescriptionSource(str(path)).get_launch_description(context)
    entities = [entity for entity in original.entities if not (
        isinstance(entity, Node)
        and perform_substitutions(context, normalize_to_list_of_substitutions(entity.node_executable))
        == 'people_tracker_node')]
    if len(original.entities) - len(entities) != 1:
        raise ValueError('expected one people tracker in the shared pipeline')
    source = LaunchDescriptionSource(LaunchDescription(entities), location=str(path))
    return [
        IncludeLaunchDescription(source, launch_arguments=arguments.items()),
        Node(package='rcpt_mujoco', executable='go2_people_tracker', name='people_tracker', output='screen',
             parameters=[str(share / 'config/pipeline.yaml'), str(site_file),
                         {'map_file': arguments['map_file']}]),
    ]
