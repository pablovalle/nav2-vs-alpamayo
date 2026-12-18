"""The whole G1 stack: lio.launch.py (relay -> RKO-LIO, or FAST-LIO with lio:=fastlio -> lio_odom + /scan),
localisation on a saved map (slam_toolbox in localization mode on the saved pose graph, the default, or AMCL on
map_server), Nav2 (config/nav2_g1.yaml over Nav2's defaults), Nav2's collision monitor (cmd_vel -> cmd_vel_safe: slows and
stops for what is in front), g1_bridge (cmd_vel_safe -> LocoClient.Move) and the voice pipeline with robot:=nav2.
The robot must start where the map began (the place file's `start` pose), standing in run mode (FSM 801).
Replay a recording without the robot: use_sim_time:=true bridge:=false, then `ros2 bag play BAG --clock`."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rcpt_bringup.nav_params import replan_bt, robot_params
from rcpt_common.floor_map import load_floor_map


# topics a run's bag holds (record:=): sensors, what the relay hands the odometry (RKO-LIO's /lidar/*, FAST-LIO's /livox/*; the
# bag's receive times against the raw /utlidar/* ones give the relay's delay and jitter, eval/g1/relay_timing.py), odometry
# (lio_odom /odom, RKO-LIO's or FAST-LIO's own), TF (map -> odom is the localisation's correction), the scan-to-map fit and
# halt, Nav2's plans and commands
RECORD_TOPICS = ['/utlidar/cloud_livox_mid360', '/utlidar/imu_livox_mid360', '/lidar/points', '/lidar/imu', '/livox/lidar',
                 '/livox/imu', '/odom', '/rko_lio/odom', '/Odometry', '/odommodestate', '/leg_odom',
                 '/tf', '/tf_static', '/scan', '/initialpose', '/localization/fit', '/localization/status',
                 '/localization/halt', '/plan', '/cmd_vel', '/cmd_vel_safe', '/goal_pose', '/telemetry/event']
# What foxglove_bridge offers (foxglove:=true; regexes): the RViz view's topics (rviz/robot_view.rviz) plus the map,
# localisation and the conversation. A client gets only the topics it subscribes to.
FOXGLOVE_TOPICS = ['^/view/(global|local)_costmap$', '^/scan$', '^/depth/obstacles$', '^/plan$', '^/local_plan$',
                   '^/tf$', '^/tf_static$', '^/map$', '^/localization/(fit|status|halt)$', '^/initialpose$',
                   '^/goal_pose$', '^/asr/transcript$', '^/safety/intent$', '^/dialogue/say$', '^/robot/escort/_action/feedback$']


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    share = get_package_share_directory('rcpt_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')
    sim_time = arg('use_sim_time').lower() == 'true'
    map_file, localization = arg('map_file'), arg('localization')
    fm = load_floor_map(map_file)
    start = fm.poses.get(fm.start)
    if start is None:
        raise RuntimeError(f'start place {fm.start!r} needs a pose: AMCL starts there')
    if arg('start_pose'):
        # "x,y,yaw_rad" in the map frame instead of the place file's start (a replay that begins mid-run, replay_loc.sh)
        start = [float(v) for v in arg('start_pose').split(',')]

    defaults = yaml.safe_load(open(os.path.join(nav2_dir, 'params', 'nav2_params.yaml')))
    overrides = yaml.safe_load(open(arg('nav2_params')))
    # keep-out zones: a keepout.yaml (costmap-filter mask, eval/g1/keepout_mask.py) next to the Nav2 map is used unless
    # keepout:=false
    nav_dir = os.path.dirname(os.path.abspath(os.path.expanduser(arg('nav_map'))))
    mask = os.path.join(nav_dir, 'keepout.yaml')
    mask = mask if arg('keepout').lower() != 'false' and os.path.exists(mask) else None
    depth = arg('depth_camera').lower() == 'true'
    params = robot_params(defaults, overrides, start, sim_time, keepout_mask=mask,
                          depth_topic='/depth/points' if depth else None)
    params_file = os.path.join(tempfile.mkdtemp(prefix='rcpt_g1_'), 'nav2_params.yaml')
    replan_hz = float(arg('replan_hz'))
    if replan_hz != 1.0:
        # the planner replans at replan_hz (Nav2's tree: 1 Hz) over the global costmap (2 Hz, nav2_g1.yaml)
        upstream = os.path.join(get_package_share_directory('nav2_bt_navigator'), 'behavior_trees',
                                'navigate_to_pose_w_replanning_and_recovery.xml')
        bt_file = os.path.join(os.path.dirname(params_file), 'navigate_to_pose.xml')
        with open(upstream) as f, open(bt_file, 'w') as out:
            out.write(replan_bt(f.read(), replan_hz))
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = bt_file
    with open(params_file, 'w') as f:
        yaml.safe_dump(params, f)

    def include(path, **launch_args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=launch_args.items())

    actions = [include(os.path.join(share, 'launch', 'lio.launch.py'),
                       use_sim_time=str(sim_time).lower(), relay=arg('relay'), lio=arg('lio'))]
    if mask:
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='filter_mask_server', output='screen',
                 parameters=[params_file]),
            Node(package='nav2_map_server', executable='costmap_filter_info_server',
                 name='costmap_filter_info_server', output='screen', parameters=[params_file]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_costmap_filters', output='screen',
                 parameters=[{'use_sim_time': sim_time, 'autostart': True,
                              'node_names': ['filter_mask_server', 'costmap_filter_info_server']}]),
        ]
    if localization == 'amcl':
        actions.append(include(os.path.join(nav2_dir, 'launch', 'bringup_launch.py'),
                               map=arg('nav_map'), params_file=params_file, use_sim_time=str(sim_time)))
    elif localization == 'slam_toolbox':
        posegraph = os.path.expanduser(arg('posegraph'))
        if not os.path.exists(posegraph + '.posegraph'):
            raise RuntimeError(f'no pose graph at {posegraph}.posegraph: pass posegraph:=/path/to/map (without extension) '
                               'or localization:=amcl')
        slam = yaml.safe_load(open(os.path.join(share, 'config', 'slam_g1.yaml')))
        slam['slam_toolbox']['ros__parameters'].update(
            mode='localization', map_file_name=posegraph, map_start_pose=list(start), use_sim_time=sim_time)
        slam_file = os.path.join(os.path.dirname(params_file), 'slam_localization.yaml')
        with open(slam_file, 'w') as f:
            yaml.safe_dump(slam, f)
        actions += [
            Node(package='slam_toolbox', executable='localization_slam_toolbox_node', name='slam_toolbox',
                 output='screen', parameters=[slam_file]),
            include(os.path.join(nav2_dir, 'launch', 'navigation_launch.py'),
                    params_file=params_file, use_sim_time=str(sim_time)),
        ]
    else:
        raise RuntimeError(f'localization must be amcl or slam_toolbox, not {localization!r}')

    monitor = arg('collision_monitor').lower() == 'true'
    if monitor:
        # cmd_vel (velocity smoother, behaviours) -> cmd_vel_safe; zones in nav2_g1.yaml (collision_monitor)
        actions += [
            Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
                 output='screen', parameters=[params_file]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_collision_monitor', output='screen',
                 parameters=[{'use_sim_time': sim_time, 'autostart': True, 'node_names': ['collision_monitor']}]),
        ]
    if arg('auto_initial_pose').lower() == 'true':
        # once, at start-up: if the scan does not fit the map at the start pose, find the right one (initial_pose.py)
        actions.append(Node(package='rcpt_robot_interface', executable='initial_pose_node', name='initial_pose',
                            output='screen', parameters=[{'use_sim_time': sim_time}]))
    if depth:
        # head RealSense D435i (depth only, 640x480 at 15 Hz) -> depth_cloud_node -> /depth/points for Nav2. Pose of camera_link in
        # base_footprint measured 2026-11-12 standing (depth floor plane: 56.1 deg down, roll -0.3, height 1.244 m; a wall seen by
        # the camera and the LiDAR agrees in bearing to 0.6 deg; x 0.05 is the URDF's offset, +-3 cm unchecked).
        actions += [
            Node(package='realsense2_camera', executable='realsense2_camera_node', name='camera', namespace='camera',
                 output='screen', parameters=[{'enable_color': False, 'enable_infra1': False, 'enable_infra2': False,
                                               'enable_gyro': False, 'enable_accel': False, 'initial_reset': True,
                                               'depth_module.depth_profile': '640x480x15'}]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount', output='screen',
                 arguments=['--x', '0.05', '--y', '0.0', '--z', '1.244', '--qx', '-0.0024', '--qy', '0.4701',
                            '--qz', '0.0013', '--qw', '0.8826', '--frame-id', 'base_footprint',
                            '--child-frame-id', 'camera_link']),
            Node(package='rcpt_robot_interface', executable='depth_cloud_node', name='depth_cloud', output='screen',
                 parameters=[{'use_sim_time': sim_time}]),
        ]
    if arg('localization_watch').lower() == 'true':
        # scan-to-map fit once a second on `localization/fit`, lost/found on `localization/status` (the demo CLI prints
        # both); relocalize:=true also searches for the pose when lost (off: nothing holds the robot meanwhile)
        actions.append(Node(package='rcpt_robot_interface', executable='localization_watch_node', name='localization_watch',
                            output='screen', parameters=[{'use_sim_time': sim_time,
                                                          'relocalize': arg('relocalize').lower() == 'true'}]))
    if arg('record'):
        # a bag of the run (make demo records each one): the raw LiDAR + IMU, so the run can be replayed through either
        # odometry (eval/g1/replay_loc.sh), and what odometry, localisation and Nav2 made of them. ~6 MB/s, 5 min files;
        # 'resilient': a robot that loses power keeps what was written
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', os.path.expanduser(arg('record')), '-d', '300',
                 '--storage-preset-profile', 'resilient', *(['--use-sim-time'] if sim_time else []),
                 '--qos-profile-overrides-path', os.path.join(share, 'config', 'utlidar_qos.yaml'), *RECORD_TOPICS],
            name='record', output='log'))
    if arg('bridge').lower() == 'true':
        actions.append(Node(package='rcpt_robot_interface', executable='g1_bridge_node', name='g1_bridge',
                            output='screen', parameters=[{'network_interface': arg('robot_iface')}],
                            remappings=[('cmd_vel', 'cmd_vel_safe')] if monitor else []))
    if arg('foxglove').lower() == 'true':
        # the robot's view over one websocket (Lichtblick, `scripts/orin.sh gui`): the reduced costmaps, scan, depth
        # obstacles, plans, TF, the map, localisation and what was heard and said. Read-only: no client publishing,
        # services or parameters, since it listens on every interface (WiFi included).
        actions.append(Node(package='rcpt_robot_interface', executable='costmap_view_node', name='costmap_view',
                            output='log', parameters=[{'global_period_s': 2.0, 'local_period_s': 1.0}]))
        actions.append(Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
                            output='log', parameters=[{
                                'port': 8765, 'address': '0.0.0.0', 'capabilities': ['connectionGraph'],
                                'use_compression': True, 'max_qos_depth': 5,
                                'topic_whitelist': FOXGLOVE_TOPICS, 'service_whitelist': ['^$'],
                                'param_whitelist': ['^$']}]))
    if arg('pipeline').lower() != 'true':
        # the pipeline (and its resource_monitor) runs on another machine: report this one's processes too
        actions.append(Node(package='rcpt_telemetry', executable='resource_monitor', name='resource_monitor',
                            output='log', parameters=[{'period_s': 5.0}]))
    if arg('pipeline').lower() == 'true':
        actions.append(include(os.path.join(share, 'launch', 'pipeline.launch.py'),
                               map_file=map_file, site_params=arg('site_params'), robot='nav2',
                               nlu_backend=arg('nlu_backend'), llama_url=arg('llama_url'), use_audio=arg('use_audio'), audio_source=arg('audio_source'), asr_url=arg('asr_url'),
                               asr_backend=arg('asr_backend'), conversation=arg('conversation'), llm_api_url=arg('llm_api_url'),
                               conversation_url=arg('conversation_url') or arg('llm_api_url'),
                               conversation_temperature=arg('conversation_temperature'),
                               conversation_slot=arg('conversation_slot'),
                               conversation_language_hint=arg('conversation_language_hint'),
                               conversation_backend=arg('conversation_backend'),
                               conversation_local_url=arg('conversation_local_url'),
                               robot_name=arg('robot_name')))
    if arg('rviz').lower() == 'true':
        actions.append(include(os.path.join(nav2_dir, 'launch', 'rviz_launch.py'), use_sim_time=str(sim_time)))
    return actions


def generate_launch_description():
    share = get_package_share_directory('rcpt_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value=os.path.join(share, 'maps', 'g1_lab.yaml'),
                              description='place file (poses, spoken-direction grid)'),
        DeclareLaunchArgument('site_params', default_value=os.path.join(share, 'config', 'site_g1_lab.yaml'),
                              description='escort places and directions origin for the place file'),
        DeclareLaunchArgument('nav_map', default_value=os.path.join(share, 'maps', 'g1_lab', 'map.yaml'),
                              description='Nav2 occupancy map (map_server yaml), for AMCL'),
        # slam_toolbox: p95 6.5 cm vs AMCL's 1.1 m on the lab replay, but it needs the robot started on the start pose
        # (eval/results/g1_nav/README.md). The lab pose graph (23 MB) stays out of git, next to its recording.
        DeclareLaunchArgument('keepout', default_value='true',
                              description='use keepout.yaml (keep-out zones) next to nav_map when it exists; false = ignore'),
        DeclareLaunchArgument('localization', default_value='slam_toolbox', description='slam_toolbox | amcl'),
        DeclareLaunchArgument('posegraph', default_value='~/.local/share/datasets/g1/2026-10-28/map_lab/map',
                              description='slam_toolbox pose graph, without extension'),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(share, 'config', 'nav2_g1.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='true when replaying a bag'),
        DeclareLaunchArgument('lio', default_value='rko', description='rko (RKO-LIO) | fastlio (FAST-LIO)'),
        DeclareLaunchArgument('relay', default_value='true', description='false when /livox/* come from a bag'),
        DeclareLaunchArgument('bridge', default_value='true', description='false: Nav2 plans but nothing moves the robot'),
        DeclareLaunchArgument('depth_camera', default_value='false',
                              description='run the head RealSense (depth) and add it to both costmaps as an obstacle source'),
        DeclareLaunchArgument('collision_monitor', default_value='true',
                              description='slow down / stop for what is in front between Nav2 and g1_bridge; false = direct'),
        DeclareLaunchArgument('replan_hz', default_value='2.0', description="global replanning rate (Nav2's default 1)"),
        DeclareLaunchArgument('localization_watch', default_value='true',
                              description='publish the live scan-to-map fit and report when localisation is lost'),
        DeclareLaunchArgument('relocalize', default_value='false',
                              description='when lost, search for the pose around the current one and publish it'),
        DeclareLaunchArgument('auto_initial_pose', default_value='true',
                              description='at start-up, search for the start pose if the scan fits the map poorly'),
        DeclareLaunchArgument('robot_iface', default_value='enp2s0', description="PC NIC on the robot's network"),
        DeclareLaunchArgument('pipeline', default_value='true', description='voice pipeline with robot:=nav2'),
        DeclareLaunchArgument('nlu_backend', default_value='rule'),
        DeclareLaunchArgument('llama_url', default_value='http://127.0.0.1:8080'),
        DeclareLaunchArgument('use_audio', default_value='false'),
        DeclareLaunchArgument('asr_backend', default_value='none', description='none | faster_whisper | nemo_server'),
        DeclareLaunchArgument('audio_source', default_value='sounddevice', description='sounddevice | g1_multicast'),
        DeclareLaunchArgument('asr_url', default_value='http://127.0.0.1:8081'),
        DeclareLaunchArgument('conversation', default_value='false', description='LLM conversation backend'),
        DeclareLaunchArgument('llm_api_url', default_value='https://api.openai.com/v1'),
        DeclareLaunchArgument('conversation_url', default_value='', description='conversation node only; empty = llm_api_url'),
        DeclareLaunchArgument('conversation_temperature', default_value='-1.0'),
        DeclareLaunchArgument('conversation_slot', default_value='-1', description="1 on the Orin's single llama-server"),
        DeclareLaunchArgument('conversation_language_hint', default_value='false'),
        DeclareLaunchArgument('conversation_backend', default_value='cloud', description='cloud | local (demo /llm cloud|local)'),
        DeclareLaunchArgument('conversation_local_url', default_value='', description="the Orin's llama-server: http://192.168.123.164:8080/v1"),
        DeclareLaunchArgument('robot_name', default_value='Itziar'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='costmap_view + read-only foxglove_bridge on :8765 (view in Lichtblick: scripts/orin.sh gui)'),
        DeclareLaunchArgument('record', default_value='',
                              description='bag the run to this directory (must not exist yet); empty = no bag'),
        DeclareLaunchArgument('start_pose', default_value='',
                              description='"x,y,yaw" (m, m, rad) in the map frame instead of the place file\'s start'),
        OpaqueFunction(function=_setup),
    ])
