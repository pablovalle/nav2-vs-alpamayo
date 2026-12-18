"""ROS adapter for a MuJoCo world. All motion is local to the simulator."""

from contextlib import nullcontext
import json
import math
import os
import random
from pathlib import Path

from rcpt_common.metamorphic.trace import Trace
from geometry_msgs.msg import TransformStamped, Twist
import numpy as np
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMsg
from sensor_msgs.msg import Image, LaserScan, PointCloud2, PointField
from std_msgs.msg import Bool, UInt64
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from rcpt_robot_interface.g1_cmd import G1Driver
from rcpt_robot_interface.sim_fidelity import configure as configure_fidelity, snapshot

from .avatars import AVATAR_ROOT_ENV, DEFAULT_AVATAR_ROOT
from .depth_camera import HeadDepthCamera
from .embodiment import resolve_models, resolve_robot, verify_g1_assets
from .g1_motion import G1Motion, OdometryModel
from .lidar_band import BandLidar, DelayLine
from .suite import parse_pedestrians
from .video import FPS, TraceRecorder
from .world import ANGLE_MIN, ANGLE_STEP, FRONT_INDICES, LASER_HEIGHT, RANGE_MAX, RANGE_MIN, PlanarWorld, Velocity


class SimLocoClient:
    """The existing G1Driver's Move/StopMove target, backed by a local velocity setpoint."""

    def __init__(self):
        self.velocity: Velocity = (0.0, 0.0, 0.0)

    def Move(self, vx, vy, vyaw, continous_move=False):  # match LocoClientLike
        self.velocity = (vx, vy, vyaw)

    def StopMove(self):
        self.velocity = (0.0, 0.0, 0.0)


class Simulator(Node):
    def __init__(self):
        super().__init__('mujoco_sim')
        scene = Path(self.declare_parameter('scene', '').value)
        start = tuple(self.declare_parameter('start_pose', [0.0, 0.0, 0.0]).value)
        obstacle_xy = tuple(self.declare_parameter('obstacle_xy', [4.8, 2.5]).value)
        obstacle = self.declare_parameter('obstacle_enabled', False).value
        show_viewer = self.declare_parameter('viewer', False).value
        viewer_camera = self.declare_parameter('viewer_camera', 'rear').value
        avatar_root = self.declare_parameter('avatar_root', '').value
        g1_root = self.declare_parameter('g1_root', '').value
        self.robot = resolve_robot(self.declare_parameter('robot', 'auto').value, g1_root)
        self.fidelity = configure_fidelity(self, self.robot)
        if self.fidelity_level in ('low', 'high'):
            resolve_robot(self.robot, g1_root, fidelity=self.fidelity_level)
        trace_dir = self.declare_parameter('trace_dir', '').value
        trace_fps = self.declare_parameter('trace_fps', FPS).value
        report_file = self.declare_parameter('report_file', '').value
        study_file = self.declare_parameter('study_trace_file', '').value
        clearance_ids = self.declare_parameter('study_clearance_ids', ['']).value
        depth_camera = self.declare_parameter('depth_camera', False).value
        rgb_camera = bool(self.declare_parameter('rgb_camera', False).value)
        pedestrians_file = self.declare_parameter('pedestrians_file', '').value
        # Preserve the measured G1 plant response. localization_mode independently
        # selects navigation state; legacy alone retains the G1 truth-error model.
        # Articulated robots always keep their physics and locomotion policy.
        motion_model = self.declare_parameter('motion_model', 'auto').value
        seed = int(self.declare_parameter('seed', 0).value)
        # 'g1': the head MID-360's cloud cut to the 0.25-1.4 m band as on the robot, with its noise and latency
        # (lidar_band.py); 'ideal': one exact plane at 0.65 m, published at once, as before.
        scan_model = self.declare_parameter('scan_model', 'auto').value
        motion_model, scan_model = resolve_models(self.robot, motion_model, scan_model, depth_camera)
        pedestrians = ()
        if pedestrians_file:
            pedestrians = parse_pedestrians(json.loads(Path(pedestrians_file).read_text(encoding='utf-8')))
        if self.robot == 'go2':
            from ament_index_python.packages import get_package_share_directory
            from .go2 import Go2World
            share = Path(get_package_share_directory('rcpt_mujoco'))
            self.world = Go2World(scene, start, obstacle_xy, share, pedestrians=pedestrians, seed=seed)
        elif self.robot == 'g1':
            from .g1 import G1World
            root, _, _, _ = verify_g1_assets(g1_root)
            self.world = G1World(scene, start, obstacle_xy, root, pedestrians=pedestrians)
        else:
            if self.fidelity_level != 'legacy':
                raise ValueError('PlanarWorld is forbidden under explicit Low/High Fidelity')
            self.world = PlanarWorld(scene, start, obstacle_xy, pedestrians=pedestrians)
        if obstacle:
            self.world.set_obstacle(True)
        self.study_trace = Trace(study_file) if study_file else None
        if self.study_trace:
            self.world.configure_study(filter(None, clearance_ids))
        realistic = motion_model == 'g1'
        # The articulated G1's policy has its own response to commands; the planar model gets the measured one.
        self.motion = G1Motion(self.world.dt, rng=random.Random(seed)) if realistic and not g1_root else None
        self.odometry = (OdometryModel(self.world.pose, rng=random.Random(seed + 1))
                         if realistic and self.localization_mode == 'legacy' else None)
        self.sensors = None
        if self.robot in ('g1','go2') and self.localization_mode != 'legacy':
            from rcpt_robot_interface.simulated_sensors import Sensors
            def raycast(origin, directions, limit):
                ids = np.empty(len(directions), dtype=np.int32)
                distances = np.empty(len(directions))
                viewer=getattr(self,"viewer",None)
                with viewer.handle.lock() if viewer else nullcontext():
                    self.world.sensor_raycast(origin,directions,ids,distances,limit,self.robot)
                return distances
            self.sensors = Sensors(self, raycast, self.fidelity)
        self._odom_stamp = None
        self.lidar = self.scan_delay = None
        if scan_model == 'g1' and self.localization_mode == 'legacy':
            self.lidar = BandLidar(self.world.raycast, rng=random.Random(seed + 2))
            self.scan_delay = DelayLine(self.lidar.p, random.Random(seed + 3))
            front = np.flatnonzero(np.abs(self.lidar.azimuths) <= math.radians(40) + 1e-9)
            self.band_front = slice(int(front[0]), int(front[-1]) + 1)
        self.client = SimLocoClient()
        if self.robot == 'go2':
            from .go2_control import Go2Driver
            self.driver = Go2Driver(self.client, self.world.config['limits'])
        else:
            self.driver = G1Driver(self.client)
        self.viewer = None

        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clock_pub = self.create_publisher(ClockMsg, '/clock', clock_qos)
        self.odom_pub = (None if self.localization_mode == 'sensor_based'
                         else self.create_publisher(Odometry, '/odom', 10))
        # Ground truth in the map frame, for the validators' oracles (/odom is the robot's own estimate).
        self.true_pub = self.create_publisher(Odometry, '/simulation/true_odom', 10)
        self.scan_pub = (None if self.sensors and self.sensors.owns_navigation_scans else
            self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data))
        self.front_pub = (None if self.sensors and self.sensors.owns_navigation_scans else
            self.create_publisher(LaserScan, '/scan_front', qos_profile_sensor_data))
        self.depth = HeadDepthCamera() if depth_camera else None
        if self.depth:
            self.depth_pub = self.create_publisher(PointCloud2, '/depth/points', qos_profile_sensor_data)
            self.depth_fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                 for i, name in enumerate('xyz')]
        self.rgb_camera = None
        self.rgb_pub = None
        if rgb_camera:
            from .rgb_camera import HeadRgbCamera

            self.rgb_camera = HeadRgbCamera(self.world.model, robot=self.robot)
            self.rgb_pub = self.create_publisher(Image, '/camera/rgb/image_raw', qos_profile_sensor_data)
        self.contacts_pub = self.create_publisher(UInt64, '/simulation/contact_steps', 10)
        self.pedestrians_pub = None
        if pedestrians:
            self.pedestrians_pub = self.create_publisher(UInt64, '/simulation/pedestrians_completed', 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        if self.robot == 'go2':
            site = self.world.model.site('go2_lidar')
            mount = self._static_transform('base_link', 'go2_lidar', tuple(map(float, site.pos)))
            (mount.transform.rotation.w, mount.transform.rotation.x,
             mount.transform.rotation.y, mount.transform.rotation.z) = map(float, site.quat)
            static = [mount]
        else:
            static = [self._static_transform('base_footprint', 'sim_laser', (0.0, 0.0, LASER_HEIGHT))]
        if self.sensors and self.robot=='g1':
            model=self.sensors.model
            if not self.sensors.owns_base_attitude:
                static.append(self._static_transform('base_footprint','base_link',(0.,0.,model.nominal_height)))
            mount=self._static_transform('base_link',model.frame,tuple(map(float,model.mount)))
            from rcpt_robot_interface.lio_odom_math import matrix_to_quat
            mount.transform.rotation.x,mount.transform.rotation.y,mount.transform.rotation.z,mount.transform.rotation.w=map(float,matrix_to_quat(model.mount_rotation))
            static.append(mount)
        if not self.odometry and self.localization_mode != 'sensor_based':
            static.append(self._static_transform('map', 'odom', (0.0, 0.0, 0.0)))
        self.static_tf.sendTransform(static)

        self.create_subscription(Twist, '/cmd_vel_safe', self._command, 10)
        if self.localization_mode == 'sensor_based':
            self.create_subscription(Odometry, '/odom', self._estimated_odom, 10)
        self.create_subscription(Bool, '/localization/halt', lambda msg: self.driver.set_halt(msg.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, '/simulation/obstacle', self._obstacle)
        if show_viewer:
            from .live_viewer import LiveViewer

            root = Path(avatar_root or os.environ.get(AVATAR_ROOT_ENV, DEFAULT_AVATAR_ROOT)).expanduser().resolve()
            self.viewer = LiveViewer(self.world, scene, pedestrians, root, viewer_camera)
        self.recorder = None
        if trace_dir:
            self.recorder = TraceRecorder(Path(trace_dir), scene, self.world, pedestrians=pedestrians, fps=trace_fps)
        from rcpt_robot_interface.sim_trace import SimTrace
        self.fidelity_trace=SimTrace(self)
        self.report_file = Path(report_file) if report_file else None
        self._report_state = None
        self._write_report()
        # The timer produces simulation time so it must run independently of /clock.
        self.create_timer(self.world.dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def _static_transform(parent, child, xyz):
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = xyz
        msg.transform.rotation.w = 1.0
        return msg

    def _command(self, msg):
        velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(map(math.isfinite, velocity)):
            velocity = (0.0, 0.0, 0.0)
        self.driver.on_cmd_vel(*velocity, self.world.data.time)

    def _estimated_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.driver.on_odom(yaw, msg.header.stamp.sec + msg.header.stamp.nanosec/1e9)

    def _obstacle(self, request, response):
        try:
            with self.viewer.handle.lock() if self.viewer else nullcontext():
                self.world.set_obstacle(request.data)
        except ValueError as exc:
            response.message = str(exc)
        else:
            response.success = True
            response.message = 'obstacle present' if request.data else 'obstacle removed'
        return response

    def _tick(self):
        if self.viewer and not self.viewer.handle.is_running():
            self.viewer.handle.close()
            self.viewer = None
        if self.world.steps % 5 == 0:  # G1Driver runs at the hardware bridge's 20 Hz cadence.
            t = self.world.data.time
            if self.localization_mode == 'sensor_based':
                pass  # Only an estimator message may refresh the odometry watchdog.
            elif self.odometry is None:
                self.driver.on_odom(self.world.pose[2], t)
            elif self.odometry.published:
                self.driver.on_odom(self.odometry.published[1][2], t)
            self.driver.tick(t)
        velocity = self.motion.step(self.client.velocity) if self.motion else self.client.velocity
        with self.viewer.handle.lock() if self.viewer else nullcontext():
            if self.study_trace:
                self.world.study_contacts.clear()
                self.world.study_clearance_steps.clear()
            self.world.step(velocity)
            self.fidelity_trace.sample(self.world,velocity,self.driver)
            if self.study_trace:
                self.study_trace.sample(
                    self.world.data.time, self.world.pose, contacts=sorted(self.world.study_contacts),
                    clearance_steps=self.world.study_clearance_steps,
                    people={p.id: p.position[:2] for p in self.world.pedestrians},
                )
        if self.odometry:
            self.odometry.update(self.world.data.time, self.world.pose, self.world.dt)
        if self.recorder:
            self.recorder.capture(self.world)
        if self.report_file and (self.world.steps % 10 == 0 or
                                 len(self.world.contacts_by_entity) > self._report_state[1]):
            self._write_report()
        stamp = Time(nanoseconds=round(self.world.data.time * 1e9)).to_msg()
        self.clock_pub.publish(ClockMsg(clock=stamp))
        if self.world.steps % 2 == 0:
            self._publish_pose(stamp)
        if self.sensors:
            self.sensors.inertial(self.world.data.qpos, self.world.data.qvel, self.world.data.time)
            self.sensors.sample(self.world.data.qpos,self.world.data.time)
            for measured, ranges in self.sensors.due(self.world.data.time):
                self._publish_scans(measured, ranges)
        elif self.world.steps % 10 == 0 and self.lidar is None:
            self._publish_scans(stamp)
        if self.lidar is not None:
            if self.world.steps % 10 == 0:
                self.scan_delay.push(self.world.data.time, self.lidar.scan(*self.world.pose))
            for measured, ranges in self.scan_delay.due(self.world.data.time):
                self._publish_band(Time(nanoseconds=round(measured * 1e9)).to_msg(), ranges)
        if self.world.steps % 20 == 0 and self.rgb_camera is not None and self.rgb_pub is not None:
            rgb = self.rgb_camera.render(self.world.data, self.world.pose)
            img = Image()
            img.header.stamp, img.header.frame_id = stamp, 'base_footprint'
            img.height, img.width = int(rgb.shape[0]), int(rgb.shape[1])
            img.encoding = 'rgb8'
            img.is_bigendian = False
            img.step = img.width * 3
            img.data = rgb.tobytes()
            self.rgb_pub.publish(img)
        if self.world.steps % 10 == 0:
            if self.depth:
                self._publish_depth(stamp)
            self.contacts_pub.publish(UInt64(data=self.world.contact_steps))
            if self.pedestrians_pub is not None:
                self.pedestrians_pub.publish(UInt64(data=self.world.pedestrians_completed))
        if self.viewer and self.world.steps % self.viewer.frame_steps == 0:
            self.viewer.sync(self.world)

    def _write_report(self):
        if self.report_file is None:
            return
        state = (self.world.contact_steps, len(self.world.contacts_by_entity), self.world.pedestrians_completed,
                 bool(getattr(self.world, 'fallen', False)))
        if state != self._report_state:
            temporary = self.report_file.with_suffix('.tmp')
            temporary.write_text(json.dumps(dict(self.world.simulation_report(),
                fidelity_level=self.fidelity_level,
                localization_mode=self.localization_mode,
                localization_backend=self.localization_backend,
                sensor_based_estimator=(
                    ('point_lio_ros2_a8e2d0d' if self.localization_backend == 'point_lio_amcl' else 'rko_lio_0.4.2')
                    if self.localization_mode == 'sensor_based' else None
                ),
                fidelity=snapshot(self),
                sensor_calibration='pending')), encoding='utf-8')
            temporary.replace(self.report_file)
            self._report_state = state

    @staticmethod
    def _transform(stamp, parent, child, pose):
        x, y, yaw = pose
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id, transform.child_frame_id = parent, child
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.rotation.z = math.sin(yaw / 2)
        transform.transform.rotation.w = math.cos(yaw / 2)
        return transform

    def _odometry(self, transform):
        msg = Odometry()
        msg.header = transform.header
        msg.child_frame_id = transform.child_frame_id
        translation = transform.transform.translation
        msg.pose.pose.position.x, msg.pose.pose.position.y = translation.x, translation.y
        msg.pose.pose.orientation = transform.transform.rotation
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = self.world.velocity
        return msg

    def _publish_pose(self, stamp):
        if self.robot == 'go2' and not getattr(getattr(self,'sensors',None),'owns_base_attitude',False):
            height, rotation = (self.world.base_in_footprint if self.localization_mode == 'legacy'
                                else (.32, (1., 0., 0., 0.)))
            base = self._static_transform('base_footprint', 'base_link', (0.0, 0.0, height))
            base.header.stamp = stamp
            (base.transform.rotation.w, base.transform.rotation.x,
             base.transform.rotation.y, base.transform.rotation.z) = map(float, rotation)
            self.tf.sendTransform(base)
        truth = self._transform(stamp, 'map', 'base_footprint', self.world.pose)
        self.true_pub.publish(self._odometry(truth))
        if self.localization_mode == 'sensor_based':
            return  # No simulator pose, twist or navigation TF enters this mode.
        if self.odometry is None:
            transform = self._transform(stamp, 'odom', 'base_footprint', self.world.pose)
            self.tf.sendTransform(transform)
            self.odom_pub.publish(self._odometry(transform))
            return
        # Like lio_odom at 10 Hz, stamped when measured; localisation's latest map -> odom at this 50 Hz.
        transforms = [self._transform(stamp, 'map', 'odom', self.odometry.map_to_odom)]
        published = self.odometry.published
        if published and published[0] != self._odom_stamp:
            self._odom_stamp = published[0]
            measured = Time(nanoseconds=round(published[0] * 1e9)).to_msg()
            transform = self._transform(measured, 'odom', 'base_footprint', published[1])
            transforms.append(transform)
            self.odom_pub.publish(self._odometry(transform))
        self.tf.sendTransform(transforms)

    def _publish_scans(self, stamp, ranges=None):
        ranges = self.world.scan() if ranges is None else ranges
        for publisher, start, distances in (
            (self.scan_pub, ANGLE_MIN, ranges),
            (self.front_pub, ANGLE_MIN + FRONT_INDICES.start * ANGLE_STEP, ranges[FRONT_INDICES]),
        ):
            msg = LaserScan()
            msg.header.stamp = stamp
            msg.header.frame_id = ('base_footprint' if self.localization_mode != 'legacy'
                                   else getattr(self.world, 'scan_frame', 'sim_laser'))
            msg.angle_min, msg.angle_increment = start, ANGLE_STEP
            msg.angle_max = start + (len(distances) - 1) * ANGLE_STEP
            msg.scan_time = self.world.dt * 10
            msg.range_min = self.sensors.model.range_min if self.sensors else getattr(self.world, 'range_min', RANGE_MIN)
            msg.range_max = self.sensors.model.range_max if self.sensors else getattr(self.world, 'range_max', RANGE_MAX)
            msg.ranges = distances.tolist()
            publisher.publish(msg)

    def _publish_band(self, stamp, ranges):
        p = self.lidar.p
        az = self.lidar.azimuths
        for publisher, indices in ((self.scan_pub, slice(None)), (self.front_pub, self.band_front)):
            distances = ranges[indices]
            msg = LaserScan()
            # pointcloud_to_laserscan's target_frame on the robot: the band is projected onto the floor.
            msg.header.stamp, msg.header.frame_id = stamp, 'base_footprint'
            msg.angle_min, msg.angle_increment = float(az[indices][0]), p.angle_increment
            msg.angle_max = float(az[indices][-1])
            msg.scan_time = self.world.dt * 10
            msg.range_min, msg.range_max = p.range_min, p.range_max
            msg.ranges = distances.tolist()
            publisher.publish(msg)

    def _publish_depth(self, stamp):
        points = self.depth.points(self.world)
        cloud = PointCloud2(height=1, width=len(points), fields=self.depth_fields, point_step=12,
                            row_step=12 * len(points), is_dense=True, data=points.tobytes())
        cloud.header.stamp, cloud.header.frame_id = stamp, 'base_footprint'
        self.depth_pub.publish(cloud)

    def destroy_node(self):
        self._write_report()
        if self.study_trace:
            self.study_trace.close()
        if self.recorder:
            self.recorder.close()
        if self.viewer:
            self.viewer.handle.close()
        if self.rgb_camera is not None:
            self.rgb_camera.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Simulator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
