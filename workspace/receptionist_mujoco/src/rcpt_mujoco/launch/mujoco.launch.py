"""Launch Nav2 and the installed receptionist pipeline against MuJoCo."""

import json
import math
import os
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.actions import RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

from rcpt_bringup.nav_params import apply_study_speed, replan_bt, robot_params
from rcpt_bringup.localization import FIDELITY_LEVELS, MODES, initial_prior, nodes as localization_nodes, resolve_fidelity
from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.scene import write_scene
from rcpt_mujoco.embodiment import resolve_models, resolve_robot, verify_g1_assets
from rcpt_mujoco.sites import SITES, load_site
from rcpt_mujoco.suite import parse_objects, parse_pedestrians
from rcpt_mujoco.video import FPS


def _include(path: Path, **arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('rcpt_mujoco'))
    receptionist = Path(get_package_share_directory('rcpt_bringup'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    site = load_site(arg('site'))
    map_file = Path(arg('map_file') or site.places).expanduser().resolve()
    site_params = str(Path(arg('site_params') or site.parameters).expanduser().resolve())
    floor = load_floor_map(map_file)
    start_pose = list(floor.poses[floor.start])
    if arg('start_pose'):
        values = json.loads(arg('start_pose'))
        if (not isinstance(values, list) or len(values) != 3
                or not all(type(value) in (int, float) and math.isfinite(value) for value in values)):
            raise ValueError('start_pose must be a JSON array of three finite numbers (x, y, yaw in radians)')
        start_pose = list(map(float, values))
    g1_root, g1_model = arg('g1_root'), None
    fidelity_arg, mode_arg = arg('fidelity'), arg('localization_mode')
    robot = resolve_robot(arg('robot'), g1_root, fidelity=fidelity_arg if fidelity_arg != 'legacy' else ('low' if mode_arg == 'ground_truth' else 'high' if mode_arg == 'sensor_based' else 'legacy'))
    fidelity_level, localization_mode, _ = resolve_fidelity(fidelity_arg, robot, localization_mode=mode_arg)
    controller = arg('controller')
    use_alpamayo = controller == 'alpamayo'
    safety_shield = arg('safety_shield') == 'true'
    depth_camera = arg('depth_camera') == 'true' and robot == 'g1' and (not use_alpamayo or safety_shield) and localization_mode == 'legacy'
    motion_model, scan_model = resolve_models(robot, arg('motion_model'), arg('scan_model'), depth_camera)
    robot_model = None
    if robot == 'go2':
        from rcpt_mujoco.go2_control import MODEL, load_config
        robot_model = share / MODEL
        go2_config = load_config(share)
    if robot == 'g1':
        g1_root_path, g1_model, _, _ = verify_g1_assets(g1_root)
        g1_root = str(g1_root_path)

    temporary = TemporaryDirectory(prefix='rcpt_mujoco_')
    work = Path(temporary.name)
    nlu_backend, llama_url = arg('nlu_backend'), arg('llama_url')
    # The original pipeline YAML sets a named nlu.backend. Override it at the same scope.
    pipeline_site = yaml.safe_load(Path(site_params).read_text(encoding='utf-8')) or {}
    pipeline_site.setdefault('nlu', {}).setdefault('ros__parameters', {}).update(
        backend=nlu_backend, llama_url=llama_url)
    if robot == 'go2':
        pipeline_site.setdefault('people_tracker', {}).setdefault('ros__parameters', {}).update(
            cruise_mps=go2_config['limits']['max_vx'], clear_m=0.85,
            scan_timeout_s=go2_config['limits']['cmd_timeout_s'])
    if localization_mode!='legacy':
        pipeline_site.setdefault('people_tracker',{}).setdefault('ros__parameters',{})['require_scan_tf']=True
    pipeline_site_params = work / 'pipeline_site.yaml'
    pipeline_site_params.write_text(yaml.safe_dump(pipeline_site), encoding='utf-8')
    objects_file = arg('objects_file')
    objects = parse_objects(json.loads(Path(objects_file).read_text(encoding='utf-8'))) if objects_file else ()
    pedestrians_file = arg('pedestrians_file')
    pedestrians = parse_pedestrians(json.loads(Path(pedestrians_file).read_text(encoding='utf-8'))) if pedestrians_file else ()
    scene, nav_map = write_scene(floor, share / 'scenes' / 'planar_g1.xml', work,
                                 g1_model=g1_model, nav_map=site.nav_map, objects=objects, layout=site.layout,
                                 pedestrians=pedestrians, robot_model=robot_model)
    defaults = yaml.safe_load((nav2 / 'params' / 'nav2_params.yaml').read_text())
    overrides = (share / 'config' / 'nav2_go2.yaml' if robot == 'go2'
                 else receptionist / 'config' / 'nav2_g1.yaml')
    robot_overrides = yaml.safe_load(overrides.read_text())
    keepout = site.nav_map.with_name('keepout.yaml') if site.nav_map else None
    if keepout is not None and not keepout.is_file():
        raise FileNotFoundError(f'the main-floor scenario needs its original keep-out mask at {keepout}')
    params = robot_params(defaults, robot_overrides, initial_pose=None, use_sim_time=True,
                          keepout_mask=str(keepout) if keepout else None,
                          depth_topic='/depth/points' if depth_camera else None)
    if robot == 'go2':
        from rcpt_mujoco.go2_pipeline import configure_nav_params
        configure_nav_params(params, static_footprint=use_alpamayo and safety_shield)
    if site.nav_map:
        # Match the physical G1 launch's 2 Hz replanning with the surveyed site.
        navigator = Path(get_package_share_directory('nav2_bt_navigator'))
        original = navigator / 'behavior_trees' / 'navigate_to_pose_w_replanning_and_recovery.xml'
        tree = work / 'navigate_to_pose.xml'
        tree.write_text(replan_bt(original.read_text(), 2.0))
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(tree)
    apply_study_speed(params, arg('study_speed_mps'))
    params_file = work / 'nav2.yaml'
    params_file.write_text(yaml.safe_dump(params), encoding='utf-8')

    def cleanup(_context):
        temporary.cleanup()

    sim_params = {'scene': str(scene), 'start_pose': start_pose, 'g1_root': g1_root, 'robot': robot,
                  'fidelity': fidelity_level, 'localization_mode': localization_mode,
                  'fidelity_config': arg('fidelity_config'),
                  'fidelity_trace': arg('record_sensors') == 'true',
                  'sensor_seed': int(arg('sensor_seed')),
                  'trace_dir': arg('trace_dir'),
                  'trace_fps': int(arg('trace_fps')),
                  'report_file': arg('report_file'), 'depth_camera': depth_camera,
                  'rgb_camera': use_alpamayo,
                  'pedestrians_file': pedestrians_file,
                  'motion_model': motion_model, 'scan_model': scan_model, 'seed': int(arg('seed')),
                  'obstacle_enabled': arg('obstacle') == 'true', 'viewer': arg('viewer') == 'true',
                  'viewer_camera': arg('viewer_camera'), 'avatar_root': arg('avatar_root')}
    sim_params.update(study_trace_file=arg('study_trace_file'),
                      study_clearance_ids=json.loads(arg('study_clearance_ids')) or [''])
    simulator_parameters = [site_params, sim_params]
    if site.obstacle_xy:
        simulator_parameters.insert(0, {'obstacle_xy': list(site.obstacle_xy)})
    headless_rgb = use_alpamayo and arg('viewer') != 'true' and sys.platform == 'linux'
    render_env = {'MUJOCO_GL': os.environ.get('MUJOCO_GL', 'egl')} if headless_rgb else None
    simulator = Node(additional_env=render_env, package='rcpt_mujoco', executable='simulator', name='mujoco_sim', output='screen',
                     parameters=simulator_parameters)
    use_nav_infra = (not use_alpamayo) or safety_shield
    nodes = ['map_server', 'collision_monitor']
    mask_nodes = []
    if keepout and not use_alpamayo:
        nodes += ['filter_mask_server', 'costmap_filter_info_server']
        mask_nodes = [
            Node(package='nav2_map_server', executable='map_server', name='filter_mask_server', output='screen',
                 parameters=[str(params_file)]),
            Node(package='nav2_map_server', executable='costmap_filter_info_server', name='costmap_filter_info_server',
                 output='screen', parameters=[str(params_file)]),
        ]
    infra_actions = [] if not use_nav_infra else [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': str(nav_map), 'use_sim_time': True}]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
             output='screen', parameters=[str(params_file)]),
        *mask_nodes,
        TimerAction(period=3.0, actions=[Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_sim',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 20.0, 'attempt_respawn_reconnection': True, 'node_names': nodes}])]),
    ]
    pipeline_arguments = dict(robot='alpamayo' if use_alpamayo else 'nav2', map_file=str(map_file),
                              site_params=str(pipeline_site_params), nlu_backend=nlu_backend, llama_url=llama_url)
    if use_alpamayo:
        pipeline_arguments.update(
            alpamayo_model=arg('alpamayo_model'),
            alpamayo_url=arg('alpamayo_url'),
            alpamayo_device=arg('alpamayo_device'),
            alpamayo_dtype=arg('alpamayo_dtype'),
            alpamayo_safety='true' if safety_shield else 'false',
        )
    if robot == 'go2' and not use_alpamayo and localization_mode=='legacy':
        from rcpt_mujoco.go2_pipeline import pipeline
        pipeline_nodes = pipeline(context, receptionist, pipeline_site_params, **pipeline_arguments)
    else:
        pipeline_nodes = [_include(receptionist / 'launch' / 'pipeline.launch.py', **pipeline_arguments)]
    nav_actions = [] if use_alpamayo else [
        GroupAction([_include(nav2 / 'launch' / 'navigation_launch.py', params_file=str(params_file),
                              use_sim_time='true', use_composition='False', autostart='true')]),
    ]
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[
            EmitEvent(event=Shutdown(reason='MuJoCo simulator exited')),
        ])),
        simulator,
        *localization_nodes(
            fidelity_level,
            initial_prior(arg('localization_initial_pose'), start_pose),
            log_file=arg('localization_log'),
            robot=robot,
            site=arg('site'),
            nav_map=site.nav_map,
            fidelity_config=arg('fidelity_config'),
            map_override=arg('localization_map'),
            navigation=nav_actions if localization_mode == 'sensor_based' else None,
            record_sensors=arg('record_sensors') == 'true',
        ),
        *infra_actions,
        *(nav_actions if localization_mode!='sensor_based' else []),
        GroupAction([
            SetParameter(name='use_sim_time', value=True),
            *pipeline_nodes,
        ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fidelity', default_value='legacy', choices=list(FIDELITY_LEVELS),
                              description='Perception/localization fidelity: low (ground_truth), high (sensor_based), or legacy'),
        DeclareLaunchArgument('localization_mode', default_value='legacy', choices=list(MODES)),
        DeclareLaunchArgument('fidelity_config', default_value=''),
        DeclareLaunchArgument('record_sensors', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('localization_map', default_value='auto'),
        DeclareLaunchArgument('localization_initial_pose', default_value=''),
        DeclareLaunchArgument('localization_log', default_value=''),
        DeclareLaunchArgument('sensor_seed', default_value='0'),
        DeclareLaunchArgument('site', default_value='validation', choices=list(SITES)),
        DeclareLaunchArgument('map_file', default_value='', description='override the site’s named places file'),
        DeclareLaunchArgument('site_params', default_value='', description='override the site’s pipeline parameters'),
        DeclareLaunchArgument('start_pose', default_value='', description='JSON array [x_m, y_m, yaw_rad]'),
        DeclareLaunchArgument('objects_file', default_value='', description='JSON file containing the case objects'),
        DeclareLaunchArgument('pedestrians_file', default_value='', description='JSON file containing pedestrian routes'),
        DeclareLaunchArgument('trace_dir', default_value='', description='record simulator state for video replay'),
        DeclareLaunchArgument('trace_fps', default_value=str(FPS), description='video trace samples per simulation second'),
        DeclareLaunchArgument('study_trace_file', default_value=''),
        DeclareLaunchArgument('study_clearance_ids', default_value='[]'),
        DeclareLaunchArgument('study_speed_mps', default_value=''),
        DeclareLaunchArgument('report_file', default_value='', description='JSON contacts and pedestrian completions'),
        DeclareLaunchArgument('nlu_backend', default_value='rule'),
        DeclareLaunchArgument('llama_url', default_value='http://127.0.0.1:8080'),
        DeclareLaunchArgument('g1_root', default_value='', description='Unitree RL Gym checkout for the walking model'),
        DeclareLaunchArgument('robot', default_value='auto', choices=['auto', 'planar', 'g1', 'go2']),
        DeclareLaunchArgument('controller', default_value='nav2', choices=['nav2', 'alpamayo']),
        DeclareLaunchArgument('safety_shield', default_value='false', choices=['false', 'true'],
                              description='when true with controller:=alpamayo, enable LiDAR collision_monitor and people_tracker'),
        DeclareLaunchArgument('alpamayo_model', default_value='nvidia/Alpamayo2-Edge-Robotics'),
        DeclareLaunchArgument('alpamayo_url', default_value=''),
        DeclareLaunchArgument('alpamayo_device', default_value='auto'),
        DeclareLaunchArgument('alpamayo_dtype', default_value='bfloat16'),
        DeclareLaunchArgument('obstacle', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('depth_camera', default_value='false', choices=['false', 'true'],
                              description='simulate the G1 head depth camera and use it for obstacle avoidance'),
        DeclareLaunchArgument('motion_model', default_value='auto', choices=['auto', 'g1', 'ideal'],
                              description='g1: the real G1’s measured response, odometry and localisation errors; '
                                          'ideal: exact commands and ground-truth odometry'),
        DeclareLaunchArgument('scan_model', default_value='auto', choices=['auto', 'g1', 'ideal', 'l1'],
                              description='g1: the head LiDAR’s 0.25-1.4 m band with the robot’s noise and latency; '
                                          'ideal: one exact plane at 0.65 m'),
        DeclareLaunchArgument('seed', default_value='0', description='random seed of the g1 motion and scan models'),
        DeclareLaunchArgument('viewer', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('viewer_camera', default_value='rear', choices=['rear', 'free'],
                              description='camera used by the live MuJoCo viewer'),
        DeclareLaunchArgument('avatar_root', default_value='', description='directory of textured pedestrian assets'),
        OpaqueFunction(function=_setup),
    ])
