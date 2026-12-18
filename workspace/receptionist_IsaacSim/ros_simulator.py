#!/usr/bin/env python3
"""ROS adapter for a PhysX world. All motion is local to the simulator."""

import json
import math
from pathlib import Path

from rcpt_common.metamorphic.trace import Trace
from geometry_msgs.msg import TransformStamped, Twist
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

from rcpt_isaacsim.depth_camera import HeadDepthCamera
from rcpt_isaacsim.suite import parse_pedestrians
from rcpt_isaacsim.world import ANGLE_MIN, ANGLE_STEP, FRONT_INDICES, RANGE_MAX, RANGE_MIN, IsaacWorld


class SimLocoClient:
    """The existing G1Driver's Move/StopMove target, backed by a local velocity setpoint."""

    def __init__(self):
        self.velocity = (0.0, 0.0, 0.0)

    def Move(self, vx, vy, vyaw, continous_move=False):  # match LocoClientLike
        self.velocity = (vx, vy, vyaw)

    def StopMove(self):
        self.velocity = (0.0, 0.0, 0.0)


class Simulator(Node):
    def __init__(self):
        super().__init__('isaac_sim')
        start = tuple(self.declare_parameter('start_pose', [0.0, 0.0, 0.0]).value)
        obstacle_xy = tuple(self.declare_parameter('obstacle_xy', [42.65, -11.02]).value)
        obstacle = self.declare_parameter('obstacle_enabled', False).value
        report_file = self.declare_parameter('report_file', '').value
        study_file = self.declare_parameter('study_trace_file', '').value
        study_video = self.declare_parameter('study_video_file', '').value
        clearance_ids = self.declare_parameter('study_clearance_ids', ['']).value
        robot = self.declare_parameter('robot', 'g1').value
        self.fidelity = configure_fidelity(self, robot)
        hall = self.declare_parameter('hall', False).value
        depth_camera = self.declare_parameter('depth_camera', robot == 'g1').value and robot == 'g1'
        rgb_camera = bool(self.declare_parameter('rgb_camera', False).value)
        people_file = self.declare_parameter('pedestrians_file', '').value
        objects_file = self.declare_parameter('objects_file', '').value
        pedestrians = parse_pedestrians(json.loads(Path(people_file).read_text())) if people_file else ()
        objects = json.loads(Path(objects_file).read_text()) if objects_file else []
        self.world = IsaacWorld(start, obstacle_xy, pedestrians, objects, study=bool(study_file),
                                clearance_ids=[name for name in clearance_ids if name], video_file=study_video,
                                robot=robot, hall=hall, rgb_camera=rgb_camera)
        self.sensors = None
        if robot in ('g1', 'go2') and self.localization_mode != 'legacy':
            from rcpt_robot_interface.simulated_sensors import Sensors
            self.sensors = Sensors(
                self,
                lambda origin, directions, limit: self.world.raycast(origin, directions, limit, full_sensors=True),
                self.fidelity,
            )
        if obstacle:
            self.world.set_obstacle(True)
        self.study_trace = Trace(study_file) if study_file else None
        self.client = SimLocoClient()
        if robot == 'go2':
            from rcpt_isaacsim.go2 import Go2Driver
            self.driver = Go2Driver(self.client, self.world.policy['limits'])
        else:
            self.driver = G1Driver(self.client)

        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clock_pub = self.create_publisher(ClockMsg, '/clock', clock_qos)
        self.odom_pub = (None if self.localization_mode == 'sensor_based'
                         else self.create_publisher(Odometry, '/odom', 10))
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
        self.rgb_pub = self.create_publisher(Image, '/camera/rgb/image_raw', qos_profile_sensor_data) if rgb_camera else None
        self.contacts_pub = self.create_publisher(UInt64, '/simulation/contact_steps', 10)
        self.pedestrians_pub = None
        if pedestrians:
            self.pedestrians_pub = self.create_publisher(UInt64, '/simulation/pedestrians_completed', 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        static = [self._static_transform('base_footprint', 'sim_laser', (0.0, 0.0, self.world.laser_height))]
        if self.localization_mode != 'sensor_based':
            static.append(self._static_transform('map', 'odom', (0.0, 0.0, 0.0)))
        if self.sensors:
            model = self.sensors.model
            if not self.sensors.owns_base_attitude:
                static.append(self._static_transform('base_footprint', 'base_link', (0., 0., model.nominal_height)))
            mount = self._static_transform('base_link', model.frame, tuple(map(float, model.mount)))
            from rcpt_robot_interface.lio_odom_math import matrix_to_quat
            mount.transform.rotation.x,mount.transform.rotation.y,mount.transform.rotation.z,mount.transform.rotation.w=map(float,matrix_to_quat(model.mount_rotation))
            static.append(mount)
        self.static_tf.sendTransform(static)

        self.create_subscription(Twist, '/cmd_vel_safe', self._command, 10)
        if self.localization_mode == 'sensor_based':
            self.create_subscription(Odometry, '/odom', self._estimated_odom, 10)
        self.create_subscription(Bool, '/localization/halt', lambda msg: self.driver.set_halt(msg.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, '/simulation/obstacle', self._obstacle)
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
        self.driver.on_cmd_vel(*velocity, self.world.time)

    def _estimated_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.driver.on_odom(yaw, msg.header.stamp.sec + msg.header.stamp.nanosec/1e9)

    def _obstacle(self, request, response):
        try:
            self.world.set_obstacle(request.data)
        except ValueError as exc:
            response.message = str(exc)
        else:
            response.success = True
            response.message = 'obstacle present' if request.data else 'obstacle removed'
        return response

    def _tick(self):
        if self.world.steps % 5 == 0:  # G1Driver runs at the hardware bridge's 20 Hz cadence.
            t = self.world.time
            if self.localization_mode != 'sensor_based':
                self.driver.on_odom(self.world.pose[2], t)
            self.driver.tick(t)
        self.world.step(self.client.velocity)
        self.fidelity_trace.sample(self.world,self.client.velocity,self.driver)
        if self.study_trace:
            self.study_trace.sample(
                self.world.time, self.world.pose, contacts=self.world.study_contacts,
                clearance_steps=self.world.study_clearance_steps,
                people={p.id: p.pose[:2] for p in self.world.pedestrians},
            )
        if self.report_file and (self.world.steps % 10 == 0 or
                                 len(self.world.contacts) > self._report_state[1]):
            self._write_report()
        stamp = Time(nanoseconds=round(self.world.time * 1e9)).to_msg()
        self.clock_pub.publish(ClockMsg(clock=stamp))
        if self.world.steps % 2 == 0:
            self._publish_pose(stamp)
        if self.rgb_pub is not None and self.world.latest_rgb is not None:
            w, h, raw = self.world.latest_rgb
            img = Image()
            img.header.stamp, img.header.frame_id = stamp, 'base_footprint'
            img.height, img.width = h, w
            img.encoding = 'rgb8'
            img.is_bigendian = False
            img.step = w * 3
            img.data = raw
            self.rgb_pub.publish(img)
        if self.sensors:
            self.sensors.sample(self.world.qpos,self.world.time)
        if self.world.steps % 10 == 0:
            if not self.sensors:
                self._publish_scans(stamp)
            if self.depth:
                self._publish_depth(stamp)
            self.contacts_pub.publish(UInt64(data=self.world.contact_steps))
            if self.pedestrians_pub is not None:
                self.pedestrians_pub.publish(UInt64(data=self.world.pedestrians_completed))
        if self.sensors:
            self.sensors.inertial(self.world.qpos, self.world.qvel, self.world.time)
            for measured, ranges in self.sensors.due(self.world.time):
                self._publish_scans(measured, ranges)

    def _write_report(self):
        if self.report_file is None:
            return
        state = (self.world.contact_steps, len(self.world.contacts), self.world.pedestrians_completed)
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

    def _publish_pose(self, stamp):
        x, y, yaw = self.world.pose
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id, transform.child_frame_id = 'odom', 'base_footprint'
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.rotation.z = math.sin(yaw / 2)
        transform.transform.rotation.w = math.cos(yaw / 2)
        msg = Odometry()
        msg.header = transform.header
        msg.child_frame_id = transform.child_frame_id
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation = transform.transform.rotation
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = self.world.velocity
        msg.header.frame_id = 'map'
        self.true_pub.publish(msg)
        if self.localization_mode == 'sensor_based':
            return
        msg.header.frame_id = 'odom'
        transform.header.frame_id = 'odom'
        self.tf.sendTransform(transform)
        self.odom_pub.publish(msg)

    def _publish_scans(self, stamp, ranges=None):
        ranges = self.world.scan() if ranges is None else ranges
        for publisher, start, distances in (
            (self.scan_pub, ANGLE_MIN, ranges),
            (self.front_pub, ANGLE_MIN + FRONT_INDICES.start * ANGLE_STEP, ranges[FRONT_INDICES]),
        ):
            msg = LaserScan()
            msg.header.stamp = stamp
            msg.header.frame_id = 'base_footprint' if self.localization_mode != 'legacy' else 'sim_laser'
            msg.angle_min, msg.angle_increment = start, ANGLE_STEP
            msg.angle_max = start + (len(distances) - 1) * ANGLE_STEP
            msg.scan_time = self.world.dt * 10
            msg.range_min, msg.range_max = ((self.sensors.model.range_min, self.sensors.model.range_max)
                                           if self.sensors else (RANGE_MIN, RANGE_MAX))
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
        self.world.close()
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


if __name__ == '__main__':
    main()
