"""Common perception/localization node wiring shared across robots, simulators, and sites."""
import hashlib
import json
import math
from pathlib import Path
import yaml

from launch.actions import TimerAction
from launch_ros.actions import Node

from rcpt_common.fidelity import FIDELITY_LEVELS, Fidelity, MODES, resolve_fidelity


def validate_mode(mode):
    if mode not in MODES:
        raise ValueError('localization_mode must be ' + ', '.join(MODES))
    return mode


def initial_prior(text, default):
    """Operator/map prior; never derived from a running simulator's live pose."""
    pose = json.loads(text) if text else list(default)
    if (not isinstance(pose, list) or len(pose) != 3
            or not all(type(v) in (float, int) and math.isfinite(v) for v in pose)):
        raise ValueError('localization_initial_pose must be finite JSON [x_m,y_m,yaw_rad]')
    return pose


def _share():
    from ament_index_python.packages import get_package_share_directory
    source = Path(__file__).resolve().parents[1]
    return source if (source / 'config/fidelity.yaml').is_file() else Path(get_package_share_directory('rcpt_bringup'))


def nodes(
    fidelity='legacy',
    initial_pose=(0., 0., 0.),
    *,
    localization_mode=None,
    use_sim_time=True,
    log_file='',
    robot='go2',
    site='',
    nav_map=None,
    fidelity_config='',
    map_override='auto',
    navigation=None,
    record_sensors=False,
):
    """Build localization, supervision, and evaluation-audit ROS nodes for the requested fidelity."""
    level, mode, backend = resolve_fidelity(fidelity, robot, localization_mode=localization_mode)
    audit_parameters = {'use_sim_time': use_sim_time, 'output_file': str(log_file)}
    if record_sensors and log_file:
        audit_parameters['sensor_archive'] = str(Path(log_file).parent / 'measurements')

    if mode != 'sensor_based':
        if log_file and level == 'low':
            profile = Fidelity(fidelity_config or None, 'low', robot=robot)
            audit_parameters['configuration_metadata'] = json.dumps(dict(
                fidelity_level=level,
                mode=mode,
                backend=None,
                robot=robot,
                site=site,
                config_sha256=profile.metadata['config_sha256'],
                locomotion_policy=profile.metadata['locomotion_policy'],
            ))
        return [
            Node(
                package='rcpt_robot_interface',
                executable='localization_metrics_node',
                output='screen',
                parameters=[audit_parameters],
            )
        ] if log_file else []

    share = _share()
    config_path = Path(fidelity_config) if fidelity_config else share / 'config/fidelity.yaml'
    profile = Fidelity(config_path, 'high', robot=robot)

    map_file = None
    if map_override == 'auto':
        if site in profile.maps:
            map_file = share / profile.maps[site].format(robot=robot)
    elif map_override != 'navigation':
        map_file = Path(map_override)

    metadata = dict(
        fidelity_level=level,
        mode=mode,
        backend=backend,
        robot=robot,
        site=site,
        config_sha256=profile.metadata['config_sha256'],
        locomotion_policy=profile.metadata['locomotion_policy'],
        prior_source='operator configuration; not simulator pose',
        imu_fused=True,
        amcl_rng_seed_controlled=False,
        amcl=profile.amcl if backend == 'point_lio_amcl' else None,
        initial_prior=profile.initial_prior,
        supervision=profile.supervision,
    )

    if map_file and backend == 'point_lio_amcl':
        if not map_file.is_file():
            raise FileNotFoundError('Missing shared localization map: ' + str(map_file))
        map_meta = json.loads(map_file.with_suffix('.json').read_text())
        if map_override == 'auto':
            from rcpt_common.simulation_sensors import Lidar, Mid360Lidar
            model = Lidar if robot == 'go2' else Mid360Lidar
            if map_meta['robot'] != robot or tuple(map_meta['height_band_m']) != model.localization_heights:
                raise ValueError('Localization map does not match the robot scan projection; regenerate it')
        map_params = yaml.safe_load(map_file.read_text())
        image = (map_file.parent / map_params['image']).read_bytes()
        if hashlib.sha256(image).hexdigest() != map_meta['image_sha256']:
            raise ValueError('Localization map checksum mismatch')
        if nav_map:
            nav_path = Path(nav_map)
            nav_params = yaml.safe_load(nav_path.read_text())
            if hashlib.sha256((nav_path.parent / nav_params['image']).read_bytes()).hexdigest() != map_meta['navigation_map_sha256']:
                raise ValueError('Localization map and navigation map have different survey sources')
        metadata['map'] = map_meta
    elif backend == 'point_lio_amcl':
        metadata['map'] = {'source': 'existing navigation map', 'topic': '/map'}

    uncertain = bool(profile.initial_prior['enabled'])
    slam = None
    amcl = None
    if backend == 'rko_slam':
        graph_rel = profile.serialized_maps.get(site, '').format(robot=robot)
        graph = (share / graph_rel) if graph_rel else None
        if graph is None or not all(graph.with_suffix(ext).is_file() for ext in ('.posegraph', '.data')):
            raise FileNotFoundError(
                f'No fixed measured SLAM Toolbox pose graph configured for site {site!r} and robot {robot!r}'
                + (f' (expected {graph})' if graph else '')
            )
        graph_metadata = json.loads(graph.with_suffix('.graph.json').read_text())
        for ext, expected in graph_metadata['resources_sha256'].items():
            if hashlib.sha256(graph.with_suffix(ext).read_bytes()).hexdigest() != expected:
                raise ValueError('Serialized graph checksum mismatch: ' + str(graph))
        if graph_metadata['robot'] != robot or graph_metadata['site'] != site:
            raise ValueError('Serialized graph does not match site and robot scan model')
        slam_yaml = share / profile.slam_toolbox['config_file']
        slam = yaml.safe_load(slam_yaml.read_text())['slam_toolbox']['ros__parameters']
        slam.update(
            use_sim_time=use_sim_time,
            mode='localization',
            odom_frame='odom',
            map_frame='map',
            base_frame='base_footprint',
            scan_topic='/localization/scan',
            enable_interactive_mode=False,
            map_file_name=str(graph),
            map_start_pose=list(map(float, initial_pose)),
        )
        metadata['serialized_graph'] = graph_metadata
        metadata['initial_prior_note'] = (
            'SLAM Toolbox consumes a configured near-pose search centre; covariance is not an AMCL particle prior'
        )
        # stack_size_to_use is consumed at SLAM Toolbox executable startup, not declared as a ROS parameter.
        metadata['startup_only_parameters'] = {'stack_size_to_use': slam['stack_size_to_use']}
        effective_slam = {k: v for k, v in slam.items() if k != 'stack_size_to_use'}
        audit_parameters.update(expected_localizer=json.dumps(effective_slam), localizer_node='slam_toolbox')
    else:
        amcl = dict(
            profile.amcl,
            use_sim_time=use_sim_time,
            global_frame_id='map',
            odom_frame_id='odom',
            base_frame_id='base_footprint',
            scan_topic='/localization/scan',
            tf_broadcast=True,
            set_initial_pose=not uncertain,
            always_reset_initial_pose=False,
            **{
                'initial_pose.x': float(initial_pose[0]),
                'initial_pose.y': float(initial_pose[1]),
                'initial_pose.yaw': float(initial_pose[2]),
            },
            robot_model_type='nav2_amcl::OmniMotionModel',
            map_topic='/localization/map' if map_file else '/map',
        )
        audit_parameters.update(expected_amcl=json.dumps(amcl))

    audit_parameters['configuration_metadata'] = json.dumps(metadata)
    result = [
        Node(
            package='rcpt_robot_interface',
            executable='localization_metrics_node',
            output='screen',
            parameters=[audit_parameters],
        )
    ] if log_file else []

    if map_file and slam is None:
        result.append(
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='localization_map_server',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'yaml_filename': str(map_file),
                    'topic_name': '/localization/map',
                    'frame_id': 'map',
                }],
            )
        )

    if backend == 'point_lio_amcl':
        from .point_lio_localization import odometry_nodes
    else:
        from .rko_localization import odometry_nodes
    result.extend(odometry_nodes(
        robot,
        use_sim_time=use_sim_time,
        output=Path(log_file).parent if log_file else None,
        config_path=config_path,
    ))

    if slam is not None:
        result.append(
            Node(
                package='slam_toolbox',
                executable='localization_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[slam],
                remappings=[('map', '/localization/map')],
            )
        )
    else:
        result.extend([
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[amcl]),
            TimerAction(period=3.0, actions=[Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'bond_timeout': 20.0,
                    'attempt_respawn_reconnection': True,
                    'node_names': (['localization_map_server'] if map_file else []) + ['amcl'],
                }],
            )]),
        ])

    if uncertain and slam is None:
        result.append(
            Node(
                package='rcpt_robot_interface',
                executable='localization_prior_node',
                output='screen',
                parameters=[dict(
                    {k: v for k, v in profile.initial_prior.items() if k != 'enabled'},
                    use_sim_time=use_sim_time,
                    pose=list(map(float, initial_pose)),
                )],
            )
        )

    sup = profile.supervision
    expected_owner = sup['expected_odom_node']
    result.extend([
        Node(
            package='rcpt_robot_interface',
            executable='localization_watch_node',
            name='localization_watch',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'simulation_supervision': True,
                'relocalize': bool(sup['relocalize']),
                'relocalize_only_halted': bool(sup['relocalize_only_halted']),
                'max_scan_age_s': float(sup['max_scan_age_s']),
            }],
            remappings=[
                ('scan', '/localization/scan'),
                ('map', '/localization/map' if map_file or slam is not None else '/map'),
                ('localization/halt', '/localization/fit_halt'),
            ],
        ),
        Node(
            package='rcpt_robot_interface',
            executable='localization_supervisor_node',
            name='localization_supervisor',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'expected_odom_node': expected_owner}],
        ),
    ])

    if navigation is not None:
        from launch.actions import EmitEvent, RegisterEventHandler
        from launch.event_handlers import OnProcessExit
        from launch.events import Shutdown

        ready = Node(
            package='rcpt_robot_interface',
            executable='localization_ready_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'expected_odom_node': expected_owner,
                'bootstrap_timeout_s': float(sup['bootstrap_timeout_s']),
                'localization_timeout_s': float(sup['localization_timeout_s']),
            }],
        )

        def started(event, context):
            return navigation if event.returncode == 0 else [
                EmitEvent(event=Shutdown(reason='Measured localization startup failed'))
            ]

        result.extend([RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=started)), ready])

    return result
