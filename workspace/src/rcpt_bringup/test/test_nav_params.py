import math
from pathlib import Path

import yaml

import pytest

from rcpt_bringup.nav_params import merge, replan_bt, robot_params
from rcpt_common.floor_map import load_floor_map
from rcpt_routing.planner import plan_route

ROOT = Path(__file__).parents[1]
LAB = ROOT / 'maps' / 'g1_lab.yaml'


def test_merge_replaces_plugin_dicts_whole_and_merges_the_rest():
    base = {'a': {'x': 1, 'y': 2}, 'FollowPath': {'plugin': 'dwb', 'sim_time': 1.7}}
    out = merge(base, {'a': {'y': 3}, 'FollowPath': {'plugin': 'rpp', 'desired_linear_vel': 0.3}})
    assert out == {'a': {'x': 1, 'y': 3}, 'FollowPath': {'plugin': 'rpp', 'desired_linear_vel': 0.3}}
    assert base['a']['y'] == 2


def test_robot_params_set_initial_pose_and_sim_time_everywhere():
    defaults = {'amcl': {'ros__parameters': {'use_sim_time': True}},
                'local_costmap': {'local_costmap': {'ros__parameters': {'use_sim_time': True}}}}
    out = robot_params(defaults, yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text()),
                       (1.0, 2.0, 0.5), use_sim_time=False)
    amcl = out['amcl']['ros__parameters']
    assert amcl['set_initial_pose'] and amcl['initial_pose'] == {'x': 1.0, 'y': 2.0, 'z': 0.0, 'yaw': 0.5}
    assert amcl['base_frame_id'] == 'base_footprint' and amcl['use_sim_time'] is False
    assert out['local_costmap']['local_costmap']['ros__parameters']['use_sim_time'] is False


def test_lab_places_have_poses_routes_and_free_map_cells():
    fm = load_floor_map(LAB)
    meta = yaml.safe_load((ROOT / 'maps' / 'g1_lab' / 'map.yaml').read_text())
    raw = (ROOT / 'maps' / 'g1_lab' / meta['image']).read_bytes()
    w, h = map(int, raw.split()[1:3])
    pixels = raw[-w * h:]
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    for pid in fm.places:
        assert plan_route(fm, fm.start, pid).success, pid
        x, y, _ = fm.poses[pid]
        col, row = math.floor((x - ox) / res), h - 1 - math.floor((y - oy) / res)
        assert pixels[row * w + col] == 254, f'{pid} pose is not on a free map pixel'


def test_global_costmap_tracks_live_scan_over_the_static_map():
    gc = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())['global_costmap']['global_costmap']['ros__parameters']
    assert gc['plugins'] == ['static_layer', 'obstacle_layer', 'inflation_layer']
    scan = gc['obstacle_layer']['scan']
    assert scan['marking'] and scan['clearing'] and scan['topic'] == '/scan'


def test_keepout_filter_added_to_both_costmaps_and_mask_nodes():
    defaults = {'global_costmap': {'global_costmap': {'ros__parameters': {'plugins': ['static_layer']}}},
                'local_costmap': {'local_costmap': {'ros__parameters': {'filters': ['other']}}}}
    out = robot_params(defaults, {}, None, use_sim_time=True, keepout_mask='/m/keepout.yaml')
    g = out['global_costmap']['global_costmap']['ros__parameters']
    loc = out['local_costmap']['local_costmap']['ros__parameters']
    assert g['filters'] == ['keepout_filter'] and loc['filters'] == ['other', 'keepout_filter']
    assert g['keepout_filter']['plugin'] == 'nav2_costmap_2d::KeepoutFilter'
    assert out['filter_mask_server']['ros__parameters']['yaml_filename'] == '/m/keepout.yaml'
    assert out['filter_mask_server']['ros__parameters']['use_sim_time'] is True
    assert out['costmap_filter_info_server']['ros__parameters']['mask_topic'] == '/filter_mask'
    assert 'filters' not in robot_params(defaults, {}, None, False)['global_costmap']['global_costmap']['ros__parameters']


def test_depth_source_added_to_both_costmaps_as_marking_only():
    defaults = {}
    out = robot_params(defaults, yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text()), None, False,
                       depth_topic='/depth/points')
    for c, sources in (('global_costmap', 'scan scan_front depth depth_floor'), ('local_costmap', 'scan depth depth_floor')):
        layer = out[c][c]['ros__parameters']['obstacle_layer']
        assert layer['observation_sources'] == sources
        assert layer['depth']['data_type'] == 'PointCloud2' and layer['depth']['clearing'] is False
        assert layer['depth']['min_obstacle_height'] == 0.20 and layer['scan']['clearing']       # the scan is untouched
        floor = layer['depth_floor']
        assert floor['clearing'] is True and floor['marking'] is False and floor['max_obstacle_height'] <= 0.15
        assert floor['raytrace_max_range'] == 1.5
    plain = robot_params({}, yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text()), None, False)
    assert plain['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']['observation_sources'] == 'scan'
    monitor = out['collision_monitor']['ros__parameters']
    assert monitor['observation_sources'] == ['scan', 'depth'] and monitor['depth']['type'] == 'pointcloud'
    assert plain['collision_monitor']['ros__parameters']['observation_sources'] == ['scan']


def test_lidar_marks_within_3_75_m_and_clears_farther_in_both_costmaps():
    cfg = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())
    for c in ('global_costmap', 'local_costmap'):
        scan = cfg[c][c]['ros__parameters']['obstacle_layer']['scan']
        assert scan['obstacle_max_range'] == 3.75 and scan['raytrace_max_range'] == 8.0


def test_inscribed_radius_is_0_32_in_both_costmaps():
    cfg = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())
    assert cfg['global_costmap']['global_costmap']['ros__parameters']['robot_radius'] == 0.32
    assert cfg['local_costmap']['local_costmap']['ros__parameters']['robot_radius'] == 0.32


def test_cruise_speed_is_0_45_with_the_smoother_and_clamp_at_0_6():
    from rcpt_robot_interface.g1_cmd import Limits
    cfg = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())
    assert cfg['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'] == 0.45
    assert cfg['velocity_smoother']['ros__parameters']['max_velocity'][0] == 0.6 == Limits().max_vx


def test_scan_beams_without_a_return_clear_in_both_costmaps():
    cfg = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())
    for c in ('global_costmap', 'local_costmap'):
        assert cfg[c][c]['ros__parameters']['obstacle_layer']['scan']['inf_is_valid'] is True


def test_local_costmap_is_6_m_wide_and_global_updates_at_2_hz():
    cfg = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())
    local = cfg['local_costmap']['local_costmap']['ros__parameters']
    assert local['width'] == local['height'] == 6
    assert cfg['global_costmap']['global_costmap']['ros__parameters']['update_frequency'] == 2.0


def test_front_scan_marks_farther_in_the_global_costmap_only():
    cfg = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())
    layer = cfg['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']
    assert layer['observation_sources'] == 'scan scan_front'
    front = layer['scan_front']
    assert front['topic'] == '/scan_front' and front['obstacle_max_range'] == 6.0 > layer['scan']['obstacle_max_range']
    assert front['clearing'] and front['raytrace_max_range'] == 8.0
    assert 'scan_front' not in cfg['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']


def test_collision_monitor_sits_between_smoother_and_bridge_and_acts_ahead_only():
    cm = yaml.safe_load((ROOT / 'config' / 'nav2_g1.yaml').read_text())['collision_monitor']['ros__parameters']
    assert (cm['cmd_vel_in_topic'], cm['cmd_vel_out_topic']) == ('cmd_vel', 'cmd_vel_safe')
    assert cm['polygons'] == ['SlowAhead', 'Approach']
    slow = cm['SlowAhead']
    xs, ys = slow['points'][0::2], slow['points'][1::2]
    assert slow['action_type'] == 'slowdown' and min(xs) >= 0.0 and max(xs) == 2.0 and max(abs(y) for y in ys) == 0.4
    assert 0.45 * slow['slowdown_ratio'] >= 0.2   # the slowed cruise still makes the G1 step
    # approach with a circle: limits closing speed, never blocks turning on the spot (a stop zone would)
    approach = cm['Approach']
    assert approach['type'] == 'circle' and approach['action_type'] == 'approach' and approach['radius'] == 0.32
    assert 'stop' not in [cm[p]['action_type'] for p in cm['polygons']]


def test_replan_bt_sets_the_rate_controller_once():
    xml = '<a><RateController hz="1.0"><ComputePathToPose/></RateController></a>'
    assert replan_bt(xml, 2.0) == '<a><RateController hz="2"><ComputePathToPose/></RateController></a>'
    with pytest.raises(ValueError):
        replan_bt('<a/>', 2.0)


def test_replan_bt_matches_the_installed_tree():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('nav2_bt_navigator')
    except Exception:
        pytest.skip('nav2_bt_navigator not installed')
    xml = (Path(share) / 'behavior_trees' / 'navigate_to_pose_w_replanning_and_recovery.xml').read_text()
    assert '<RateController hz="2">' in replan_bt(xml, 2.0)
