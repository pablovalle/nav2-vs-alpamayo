"""Nav2 parameters for a robot: nav2_bringup's defaults with a robot's overrides merged in (no ROS needed)."""
from __future__ import annotations

import copy


def merge(base: dict, over: dict) -> dict:
    """Recursive merge of `over` into a copy of `base`. A dict with a `plugin` key replaces the base one whole: a
    different plugin has different parameters, and the old plugin's keys would only confuse whoever reads them."""
    out = copy.deepcopy(base)
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict) and 'plugin' not in value:
            out[key] = merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def with_keepout(params: dict, mask_yaml: str) -> dict:
    """Adds Nav2's keep-out costmap filter to both costmaps (the global one makes the planner route around the zones,
    the local one stops the controller entering them) and the sections of the two nodes that serve the mask
    (`filter_mask_server`, `costmap_filter_info_server`; the launch starts them with a lifecycle manager)."""
    for costmap in ('global_costmap', 'local_costmap'):
        node = params[costmap][costmap]['ros__parameters']
        node['filters'] = [*node.get('filters', []), 'keepout_filter']
        node['keepout_filter'] = {'plugin': 'nav2_costmap_2d::KeepoutFilter', 'enabled': True,
                                  'filter_info_topic': '/costmap_filter_info'}
    params['filter_mask_server'] = {'ros__parameters': {'frame_id': 'map', 'topic_name': '/filter_mask',
                                                         'yaml_filename': mask_yaml}}
    params['costmap_filter_info_server'] = {'ros__parameters': {
        'type': 0, 'filter_info_topic': '/costmap_filter_info', 'mask_topic': '/filter_mask', 'base': 0.0,
        'multiplier': 1.0}}
    return params


def with_depth(params: dict, topic: str = '/depth/points') -> dict:
    """Adds the head depth camera's cloud (depth_cloud_node) to both costmaps, as two sources:
    `depth` marks the points from 0.20 m above the floor (the floor's own depth noise and small mount errors stay below
    that), out to 2.5 m, and never clears: the camera looks 56 deg down, so clearing with its obstacle points would
    only ever clear cells in front of obstacles it still sees;
    `depth_floor` only clears: it takes the floor-level points (up to 0.15 m) and raytraces to them within 1.5 m, so a
    mark the camera has stopped seeing (a person who walked on) is removed when it sees the floor there again. The costmap
    applies clearing before marking in each update, so what the LiDAR or the camera sees now stays marked."""
    for costmap in ('global_costmap', 'local_costmap'):
        layer = params[costmap][costmap]['ros__parameters']['obstacle_layer']
        layer['observation_sources'] = f"{layer['observation_sources']} depth depth_floor"
        layer['depth'] = {'topic': topic, 'data_type': 'PointCloud2', 'marking': True, 'clearing': False,
                          'min_obstacle_height': 0.20, 'max_obstacle_height': 1.4, 'obstacle_min_range': 0.0,
                          'obstacle_max_range': 2.5, 'raytrace_min_range': 0.0, 'raytrace_max_range': 0.0}
        layer['depth_floor'] = {'topic': topic, 'data_type': 'PointCloud2', 'marking': False, 'clearing': True,
                                'min_obstacle_height': -1.0, 'max_obstacle_height': 0.15, 'obstacle_min_range': 0.0,
                                'obstacle_max_range': 1.5, 'raytrace_min_range': 0.0, 'raytrace_max_range': 1.5}
    monitor = params.get('collision_monitor', {}).get('ros__parameters')
    if monitor is not None:
        # the camera sees low or overhanging things in front that the scan's 0.30-1.4 m band misses, and a person close in front
        monitor['observation_sources'] = [*monitor['observation_sources'], 'depth']
        monitor['depth'] = {'type': 'pointcloud', 'topic': topic, 'min_height': 0.20, 'max_height': 1.4}
    return params


def replan_bt(xml: str, hz: float) -> str:
    """nav2_bt_navigator's navigate-to-pose tree with the replanning rate (its RateController around ComputePathToPose,
    1 Hz upstream) set to `hz`: read from the installed tree, so everything else follows the Nav2 release."""
    old = '<RateController hz="1.0">'
    if xml.count(old) != 1:
        raise ValueError(f'expected one {old} in the behaviour tree, found {xml.count(old)}')
    return xml.replace(old, f'<RateController hz="{hz:g}">')


def robot_params(defaults: dict, overrides: dict, initial_pose: tuple[float, float, float] | None,
                 use_sim_time: bool, keepout_mask: str | None = None, depth_topic: str | None = None) -> dict:
    """Merged params; AMCL starts at initial_pose (x m, y m, yaw rad) when given; use_sim_time on every node;
    keepout_mask (a map_server yaml) adds the keep-out filter, depth_topic (a PointCloud2) the depth-camera obstacle source."""
    params = merge(defaults, overrides)
    if keepout_mask:
        with_keepout(params, keepout_mask)
    if depth_topic:
        with_depth(params, depth_topic)
    if initial_pose is not None:
        x, y, yaw = initial_pose
        params['amcl']['ros__parameters'].update(
            set_initial_pose=True, initial_pose={'x': x, 'y': y, 'z': 0.0, 'yaw': yaw})
    for section in params.values():
        _set_sim_time(section, use_sim_time)
    return params


def _set_sim_time(section: dict, value: bool):
    if 'ros__parameters' in section:
        section['ros__parameters']['use_sim_time'] = value
    for sub in section.values():
        if isinstance(sub, dict) and sub is not section.get('ros__parameters'):
            _set_sim_time(sub, value)



def apply_study_speed(params, requested):
    """Change only the simulated controller's cruise setpoint for a study trial."""
    import math

    if not requested:
        return
    speed = float(requested)
    controller = params['controller_server']['ros__parameters']['FollowPath']
    limit = params['velocity_smoother']['ros__parameters']['max_velocity'][0]
    if not math.isfinite(speed) or not controller['desired_linear_vel'] < speed <= min(limit, 0.6):
        raise ValueError('study_speed_mps must exceed the configured cruise speed and respect the G1 speed limit')
    controller['desired_linear_vel'] = speed
