"""Launch Nav2 and the installed receptionist pipeline against Isaac Sim."""

import json
import math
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
from rcpt_isaacsim.sites import SITES, load_site


def _include(path: Path, **arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    receptionist = Path(get_package_share_directory('rcpt_bringup'))
    robot = arg('robot')
    fidelity_level, localization_mode, _ = resolve_fidelity(
        arg('fidelity'), robot, localization_mode=arg('localization_mode')
    )
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    hall = arg('site') == 'hall_mu'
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
    temporary = TemporaryDirectory(prefix='rcpt_isaacsim_')
    work = Path(temporary.name)
    nlu_backend, llama_url = arg('nlu_backend'), arg('llama_url')
    # The original pipeline YAML sets a named nlu.backend. Override it at the same scope.
    pipeline_site = yaml.safe_load(Path(site_params).read_text(encoding='utf-8')) or {}
    pipeline_site.setdefault('nlu', {}).setdefault('ros__parameters', {}).update(
        backend=nlu_backend, llama_url=llama_url)
    if localization_mode!='legacy':
        pipeline_site.setdefault('people_tracker',{}).setdefault('ros__parameters',{})['require_scan_tf']=True
    pipeline_site_params = work / 'pipeline_site.yaml'
    pipeline_site_params.write_text(yaml.safe_dump(pipeline_site), encoding='utf-8')
    defaults = yaml.safe_load((nav2 / 'params' / 'nav2_params.yaml').read_text())
    controller = arg('controller')
    use_alpamayo = controller == 'alpamayo'
    safety_shield = arg('safety_shield') == 'true'
    if robot == 'go2':
        from rcpt_isaacsim.go2 import assets
        assets()
        nav_config = Path(__file__).with_name('policy') / 'nav2_go2.yaml'
    else:
        nav_config = receptionist / 'config' / 'nav2_g1.yaml'
    robot_config = yaml.safe_load(nav_config.read_text())
    if hall:
        robot_config.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})['default_server_timeout'] = 200
    keepout = site.nav_map.with_name('keepout.yaml') if not hall else None
    if keepout is not None and not keepout.is_file():
        raise FileNotFoundError(f'the main-floor scenario needs its original keep-out mask at {keepout}')
    depth_camera = arg('depth_camera') == 'true' and robot == 'g1' and (not use_alpamayo or safety_shield) and localization_mode=='legacy'
    params = robot_params(defaults, robot_config, initial_pose=None, use_sim_time=True,
                          keepout_mask=str(keepout) if keepout else None,
                          depth_topic='/depth/points' if depth_camera else None)
    if robot == 'go2':
        for costmap in ('local_costmap', 'global_costmap'):
            params[costmap][costmap]['ros__parameters'].pop('robot_radius', None)
        if use_alpamayo and safety_shield:
            # Alpamayo does not start the local costmap that publishes the footprint.
            footprint = json.loads(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
            approach = params['collision_monitor']['ros__parameters']['Approach']
            approach.pop('footprint_topic', None)
            approach['points'] = [coordinate for vertex in footprint for coordinate in vertex]
    if keepout:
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

    sim_params = {
        'fidelity': fidelity_level,
        'localization_mode': localization_mode,
        'fidelity_config': arg('fidelity_config'),
        'fidelity_trace': arg('record_sensors') == 'true',
        'sensor_seed': int(arg('sensor_seed')),
        'start_pose': start_pose, 'robot': robot, 'hall': hall, 'report_file': arg('report_file'),
        'depth_camera': depth_camera, 'rgb_camera': use_alpamayo,
        'pedestrians_file': arg('pedestrians_file'), 'objects_file': arg('objects_file'),
        'obstacle_enabled': arg('obstacle') == 'true', 'obstacle_xy': list(site.obstacle_xy),
    }
    sim_params.update(study_trace_file=arg('study_trace_file'), study_video_file=arg('study_video_file'),
                      study_clearance_ids=json.loads(arg('study_clearance_ids')) or [''])
    simulator = Node(executable=str(Path(__file__).with_name('ros_simulator.py')),
                     name='isaac_sim', output='screen', parameters=[sim_params],
                     sigterm_timeout='30' if arg('study_video_file') else '5')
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
             parameters=[{'yaml_filename': str(site.nav_map), 'use_sim_time': True}]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
             output='screen', parameters=[str(params_file)]),
        *mask_nodes,
        TimerAction(period=3.0, actions=[Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_sim',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 20.0, 'attempt_respawn_reconnection': True, 'node_names': nodes}])]),
    ]
    nav_actions = [] if use_alpamayo else [
        GroupAction([_include(nav2 / 'launch' / 'navigation_launch.py', params_file=str(params_file),
                              use_sim_time='true', use_composition='False', autostart='true')]),
    ]
    pipeline_kwargs = dict(
        robot='alpamayo' if use_alpamayo else 'nav2',
        map_file=str(map_file),
        site_params=str(pipeline_site_params),
        nlu_backend=nlu_backend,
        llama_url=llama_url,
    )
    if use_alpamayo:
        pipeline_kwargs.update(
            alpamayo_model=arg('alpamayo_model'),
            alpamayo_url=arg('alpamayo_url'),
            alpamayo_device=arg('alpamayo_device'),
            alpamayo_dtype=arg('alpamayo_dtype'),
            alpamayo_safety='true' if safety_shield else 'false',
        )
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[
            EmitEvent(event=Shutdown(reason='Isaac Sim exited')),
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
            _include(receptionist / 'launch' / 'pipeline.launch.py', **pipeline_kwargs),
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
        DeclareLaunchArgument('robot', default_value='g1', choices=['g1', 'go2']),
        DeclareLaunchArgument('controller', default_value='nav2', choices=['nav2', 'alpamayo']),
        DeclareLaunchArgument('safety_shield', default_value='false', choices=['false', 'true'],
                              description='when true with controller:=alpamayo, enable LiDAR collision_monitor and people_tracker'),
        DeclareLaunchArgument('alpamayo_model', default_value='nvidia/Alpamayo2-Edge-Robotics'),
        DeclareLaunchArgument('alpamayo_url', default_value=''),
        DeclareLaunchArgument('alpamayo_device', default_value='auto'),
        DeclareLaunchArgument('alpamayo_dtype', default_value='bfloat16'),
        DeclareLaunchArgument('site', default_value='g1_mainfloor_realistic', choices=list(SITES)),
        DeclareLaunchArgument('map_file', default_value='', description='override the site’s named places file'),
        DeclareLaunchArgument('site_params', default_value='', description='override the site’s pipeline parameters'),
        DeclareLaunchArgument('start_pose', default_value='', description='JSON array [x_m, y_m, yaw_rad]'),
        DeclareLaunchArgument('objects_file', default_value='', description='JSON file containing the case objects'),
        DeclareLaunchArgument('pedestrians_file', default_value='', description='JSON file containing pedestrian routes'),
        DeclareLaunchArgument('study_trace_file', default_value=''),
        DeclareLaunchArgument('study_video_file', default_value=''),
        DeclareLaunchArgument('study_clearance_ids', default_value='[]'),
        DeclareLaunchArgument('study_speed_mps', default_value=''),
        DeclareLaunchArgument('report_file', default_value='', description='JSON contacts and pedestrian completions'),
        DeclareLaunchArgument('nlu_backend', default_value='rule'),
        DeclareLaunchArgument('llama_url', default_value='http://127.0.0.1:8080'),
        DeclareLaunchArgument('obstacle', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('depth_camera', default_value='true', choices=['false', 'true'],
                              description='simulate the G1 head depth camera and use it for obstacle avoidance'),
        OpaqueFunction(function=_setup),
    ])
