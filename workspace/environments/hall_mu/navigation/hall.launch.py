"""Hall-local wiring of the existing simulator, Nav2 and receptionist pipeline."""
from pathlib import Path
import json
import os
import sys
import math
import hashlib

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from prepare import HALL, compatible_scene
from rcpt_bringup.nav_params import apply_study_speed, merge, robot_params
from rcpt_bringup.localization import FIDELITY_LEVELS, MODES, initial_prior, nodes as localization_nodes, resolve_fidelity
from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.embodiment import verify_g1_assets
from rcpt_mujoco.go2_pipeline import configure_nav_params, pipeline
from rcpt_mujoco.sites import load_site
from rcpt_mujoco.suite import parse_objects, parse_pedestrians


def setup(context):
    arg=lambda name:LaunchConfiguration(name).perform(context)
    work=Path(os.environ['HALL_NAV_RUN']);work.mkdir(parents=True,exist_ok=True)
    metadata=json.loads((HERE/'map.json').read_text())
    changed=[name for name,digest in metadata['source_files'].items()
             if hashlib.sha256((HALL/name).read_bytes()).hexdigest()!=digest]
    if changed:
        raise RuntimeError('Hall geometry changed: regenerate the navigation map with navigation/prepare.py before running. '+', '.join(changed[:3]))
    preset = load_site('hall_mu')
    places = preset.places
    floor = load_floor_map(places)
    robot = arg('robot')
    fidelity_level, localization_mode, _ = resolve_fidelity(arg('fidelity'), robot, localization_mode=arg('localization_mode'))
    controller = arg('controller')
    use_alpamayo = controller == 'alpamayo'
    safety_shield = arg('safety_shield') == 'true'
    g1_root = None
    if robot == 'g1':
        if not arg('g1_root'):
            raise ValueError('Hall G1 requires g1_root')
        g1_root, _, _, _ = verify_g1_assets(arg('g1_root'))
    objects_file, pedestrians_file = arg('objects_file'), arg('pedestrians_file')
    objects = parse_objects(json.loads(Path(objects_file).read_text())) if objects_file else ()
    pedestrians = parse_pedestrians(json.loads(Path(pedestrians_file).read_text())) if pedestrians_file else ()
    scene = compatible_scene(work / 'scene', g1_root, objects=objects, pedestrians=pedestrians)
    bringup=Path(get_package_share_directory('rcpt_bringup'))
    nav2=Path(get_package_share_directory('nav2_bringup'))
    share=Path(get_package_share_directory('rcpt_mujoco'))
    defaults=yaml.safe_load((nav2/'params/nav2_params.yaml').read_text())
    nav_config = share / 'config/nav2_go2.yaml' if robot == 'go2' else bringup / 'config/nav2_g1.yaml'
    overrides = yaml.safe_load(nav_config.read_text())
    # Match main's G1 BT service timeout fix, without changing shared robot files.
    overrides=merge(overrides,{'bt_navigator':{'ros__parameters':{'default_server_timeout':200}}})
    params=robot_params(defaults,overrides,initial_pose=None,use_sim_time=True)
    if robot == 'go2':
        configure_nav_params(params, static_footprint=use_alpamayo and safety_shield)
    apply_study_speed(params, arg('study_speed_mps'))
    parameter_file=work/'nav2.yaml';parameter_file.write_text(yaml.safe_dump(params))
    site = yaml.safe_load(preset.parameters.read_text())
    site.setdefault('nav2_escort',{}).setdefault('ros__parameters',{})['route_log_dir'] = str(Path.cwd() / 'telemetry_out' if arg('report_file') else work / 'routes')
    if localization_mode!='legacy':
        site.setdefault('people_tracker',{}).setdefault('ros__parameters',{})['require_scan_tf']=True
    site_file=work/'site.yaml';site_file.write_text(yaml.safe_dump(site))
    start=json.loads(arg('start_pose')) if arg('start_pose') else list(floor.poses[floor.start])
    if len(start)!=3 or not all(isinstance(v,(float,int)) and math.isfinite(v) for v in start):
        raise ValueError('start_pose must be finite x/y/yaw radians')
    nav_map = preset.nav_map
    blocked = arg('blocked_goal')
    obstacle_xy = list(preset.obstacle_xy)
    if blocked:
        from PIL import Image,ImageDraw
        from prepare import cell,RESOLUTION
        targets={name:pose for goals in floor.candidates.values() for name,pose in goals.items()}
        if blocked not in floor.candidates['restroom']:raise ValueError('blocked_goal must identify one restroom approach')
        obstacle_xy=list(targets[blocked][:2]);c,r=cell(obstacle_xy)
        image=Image.open(HERE/'map.pgm');draw=ImageDraw.Draw(image);radius=.8/RESOLUTION
        draw.ellipse((c-radius,r-radius,c+radius,r+radius),fill=0);image.save(work/'restricted.pgm')
        map_params=yaml.safe_load(nav_map.read_text());map_params['image']='restricted.pgm'
        nav_map=work/'restricted.yaml';nav_map.write_text(yaml.safe_dump(map_params))
    viewer_prefix=['python3 '+str(HERE/'visual.py')+' live'] if arg('viewer')=='true' else None
    headless_rgb = use_alpamayo and viewer_prefix is None and sys.platform == 'linux'
    render_env = {'MUJOCO_GL': os.environ.get('MUJOCO_GL', 'egl')} if headless_rgb else None
    simulator=Node(additional_env=render_env,package='rcpt_mujoco',executable='simulator',prefix=viewer_prefix,name='mujoco_sim',output='screen',parameters=[{
        'scene':str(scene),'robot':robot,'g1_root':str(g1_root or ''),'start_pose':start,'obstacle_xy':obstacle_xy,
        'obstacle_enabled':bool(blocked),'depth_camera':False,'rgb_camera':use_alpamayo,'motion_model':'ideal',
        'scan_model':'l1' if robot == 'go2' else 'ideal',
        'fidelity': fidelity_level,
        'localization_mode': localization_mode,
        'fidelity_config': arg('fidelity_config'),
        'fidelity_trace': arg('record_sensors') == 'true',
        'sensor_seed': int(arg('sensor_seed')),
        'trace_dir':arg('trace_dir'),'trace_fps':int(arg('trace_fps')),
        'seed': int(arg('seed')), 'pedestrians_file': pedestrians_file,
        'study_trace_file': arg('study_trace_file'),
        'study_clearance_ids': json.loads(arg('study_clearance_ids')) or [''],
        'viewer':arg('viewer')=='true','viewer_camera':'rear','report_file': arg('report_file') or str(work / 'contacts.json')}])
    pipeline_args = dict(robot='alpamayo' if use_alpamayo else 'nav2', map_file=str(places), site_params=str(site_file),
                         nlu_backend=arg('nlu_backend'), llama_url=arg('llama_url'), conversation='false', tts_backend='log', telemetry='false')
    if use_alpamayo:
        pipeline_args.update(
            alpamayo_model=arg('alpamayo_model'),
            alpamayo_url=arg('alpamayo_url'),
            alpamayo_device=arg('alpamayo_device'),
            alpamayo_dtype=arg('alpamayo_dtype'),
            alpamayo_safety='true' if safety_shield else 'false',
        )
    pipeline_nodes = (pipeline(context, bringup, site_file, **pipeline_args) if robot == 'go2' and not use_alpamayo and localization_mode=='legacy' else [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup / 'launch/pipeline.launch.py')),
                                 launch_arguments=pipeline_args.items())
    ])
    use_nav_infra = (not use_alpamayo) or safety_shield
    infra_actions = [] if not use_nav_infra else [
        Node(package='nav2_map_server',executable='map_server',name='map_server',output='screen',
             parameters=[{'yaml_filename':str(nav_map),'use_sim_time':True}]),
        Node(package='nav2_collision_monitor',executable='collision_monitor',name='collision_monitor',
             parameters=[str(parameter_file)],output='screen'),
        TimerAction(period=3.0,actions=[Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_hall',
             parameters=[{'use_sim_time':True,'autostart':True,'bond_timeout':20.0,'attempt_respawn_reconnection':True,'node_names':['map_server','collision_monitor']}])]),
    ]
    nav_actions = [] if use_alpamayo else [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav2/'launch/navigation_launch.py')),
             launch_arguments={'params_file':str(parameter_file),'use_sim_time':'true','use_composition':'False','autostart':'true'}.items()),
    ]
    capture = [ExecuteProcess(cmd=[sys.executable, str(HERE/'conversation.py'),
        str(Path(arg('trace_dir'))/'conversation.jsonl'), '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen')] if arg('trace_dir') else []
    loc_log = arg('localization_log') or str(work / 'localization.csv')
    return [RegisterEventHandler(OnProcessExit(target_action=simulator,on_exit=[EmitEvent(event=Shutdown(reason='Hall simulator exited'))])),
        simulator,
        *localization_nodes(
            fidelity_level,
            initial_prior(arg('localization_initial_pose'), start),
            log_file=loc_log,
            robot=robot,
            site='hall_mu',
            nav_map=HERE / 'map.yaml',
            fidelity_config=arg('fidelity_config'),
            map_override=arg('localization_map'),
            navigation=nav_actions if localization_mode == 'sensor_based' else None,
            record_sensors=arg('record_sensors') == 'true',
        ),
        *infra_actions,
        *(nav_actions if localization_mode!='sensor_based' else []),
        GroupAction([SetParameter(name='use_sim_time',value=True),*pipeline_nodes]), *capture]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('robot', default_value='go2', choices=['g1', 'go2']),
        DeclareLaunchArgument('fidelity', default_value='legacy', choices=list(FIDELITY_LEVELS)),
        DeclareLaunchArgument('localization_mode', default_value='legacy', choices=list(MODES)),
        DeclareLaunchArgument('fidelity_config', default_value=''),
        DeclareLaunchArgument('record_sensors', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('localization_map', default_value='auto'),
        DeclareLaunchArgument('localization_initial_pose', default_value=''),
        DeclareLaunchArgument('localization_log', default_value=''),
        DeclareLaunchArgument('sensor_seed', default_value='0'),
        DeclareLaunchArgument('controller', default_value='nav2', choices=['nav2', 'alpamayo']),
        DeclareLaunchArgument('safety_shield', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('alpamayo_model', default_value='nvidia/Alpamayo2-Edge-Robotics'),
        DeclareLaunchArgument('alpamayo_url', default_value=''),
        DeclareLaunchArgument('alpamayo_device', default_value='auto'),
        DeclareLaunchArgument('alpamayo_dtype', default_value='bfloat16'),
        DeclareLaunchArgument('g1_root', default_value=''),
        DeclareLaunchArgument('viewer',default_value='false'),
        DeclareLaunchArgument('trace_dir',default_value=''),
        DeclareLaunchArgument('trace_fps', default_value='50'),
        DeclareLaunchArgument('start_pose', default_value=''), DeclareLaunchArgument('blocked_goal', default_value=''),
        DeclareLaunchArgument('objects_file', default_value=''), DeclareLaunchArgument('pedestrians_file', default_value=''),
        DeclareLaunchArgument('report_file', default_value=''), DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('study_trace_file', default_value=''), DeclareLaunchArgument('study_clearance_ids', default_value='[]'),
        DeclareLaunchArgument('study_speed_mps', default_value=''), DeclareLaunchArgument('nlu_backend', default_value='rule'),
        DeclareLaunchArgument('llama_url', default_value='http://127.0.0.1:8080'),
        OpaqueFunction(function=setup)])
