"""Turns FAST-LIO's /Odometry (pose of its IMU frame in `camera_init`) into what Nav2 expects: a 2D
`odom -> base_footprint` transform and nav_msgs/Odometry on /odom with the base's planar velocity.
Also publishes the static `odom -> camera_init` so FAST-LIO's own `camera_init -> body` (and its body-frame cloud)
stay connected to the robot's tree. If the LIO restarts at its origin (RKO-LIO's reset_on_registration_error, or a
respawn), the odometry is stitched on where it was (ResetStitcher) and `odom -> camera_init` is re-sent with that
offset, so neither Nav2 nor the scan sees a jump. "Where it was" includes the turn the IMU measured while the LIO was
silent (`imu_topic`, GapBridge) and the last velocity held over the gap. With `level_z` (default) `odom -> camera_init` is sent with every LIO
message and its z is chosen so the IMU stays at its mounting height above the base: the LIO's z estimate drifts, and the
drift lifted the floor into the scan band. With `auto_level` (default) the mount's height, roll and pitch are re-measured
once, on the floor in the first `auto_level_scans` raw LiDAR clouds (`cloud_topic`, the relay's /lidar/points, moved into the
IMU frame by `cloud_in_imu`; not the LIO's de-skewed cloud, which is distorted while the LIO settles and glitches now and then;
the robot stands on the start pose),
since the G1's tilt changes by ~+-1 deg each time it stands up; imu_in_base is the fallback. The service `robot/level_floor`
(std_srvs/Trigger, the demo CLI's /level) measures it again on demand, robot standing still: the base keeps its x, y and
heading, the IMU's height and tilt above it are re-set from the floor (relevel_origin), and the result is published on
`robot/floor_level`. Maths in lio_odom_math.py and
floor_level.py."""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from rcpt_common.events import EventPublisher

from .floor_level import level_mount
from .livox_cloud import cloud_array
from .lio_odom_math import (GapBridge, ResetStitcher, flatten, level_to_mount_height, matrix_to_quat, mount_transform,
                            planar_matrix, planar_twist, quat_to_matrix, relevel_origin, transform, yaw_rate_in_base)


def _tf(stamp, parent, child, t):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = (float(v) for v in t[:3, 3])
    q = matrix_to_quat(t[:3, :3])
    (msg.transform.rotation.x, msg.transform.rotation.y,
     msg.transform.rotation.z, msg.transform.rotation.w) = (float(v) for v in q)
    return msg


class LioOdom(Node):
    def __init__(self):
        super().__init__('lio_odom')
        # Pose of FAST-LIO's IMU in the base frame, [x, y, z, roll, pitch, yaw] (m, rad). On the G1: from the URDF.
        self.declare_parameter('imu_in_base', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('base_link_frame', '')  # opt-in: measured base-centre attitude, never simulator pose
        self.declare_parameter('lio_frame', 'camera_init')
        self.declare_parameter('lio_topic', '/Odometry')
        self.declare_parameter('velocity_smoothing', 0.5)   # exponential smoothing of the differenced velocity
        self.declare_parameter('restart_jump_m', 0.5)       # a jump this large between two poses = the LIO restarted
        self.declare_parameter('restart_jump_rad', 0.5)
        self.declare_parameter('level_z', True)             # keep the IMU at its mounting height above the base (ignore the LIO's z)
        self.declare_parameter('reset_log', '')             # file the restarts are appended to (wall time, pose, gap); '' = off
        # the LIO's IMU (its frame = imu_in_base): its yaw rate bridges the gap before a restart; '' = no bridging
        self.declare_parameter('imu_topic', '')
        # re-measure the mount's height, roll and pitch on the floor in the first raw LiDAR clouds
        self.declare_parameter('auto_level', True)
        self.declare_parameter('cloud_topic', '')            # '' = no auto-level
        self.declare_parameter('cloud_in_imu', [0.0, 0.0, 0.0])   # the cloud's origin in the IMU frame (no rotation)
        self.declare_parameter('auto_level_scans', 10)
        self.declare_parameter('auto_level_max_dev_deg', 6.0)   # further from imu_in_base than this = not the floor: keep it
        self.declare_parameter('auto_level_max_dz_m', 0.15)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._mount_cfg = [float(v) for v in p('imu_in_base')]
        self._mount = mount_transform(self._mount_cfg)
        self._ci = self._mount   # the LIO origin (camera_init) in odom before the stitch offset; = the mount until /level
        self._t_ci_b = None      # the IMU's latest pose in camera_init
        self._odom_frame, self._base_frame, self._alpha = p('odom_frame'), p('base_frame'), p('velocity_smoothing')
        self._prev = None        # (t, (x, y, yaw))
        self._twist = (0.0, 0.0, 0.0)
        self._stitch = ResetStitcher(float(p('restart_jump_m')), float(p('restart_jump_rad')))
        self._lio_frame = p('lio_frame')
        self._reset_log = p('reset_log')
        self._last_rx = None     # monotonic time of the previous LIO message
        self._bridge = GapBridge()

        self._base_link_frame=p('base_link_frame')
        self._level_z = bool(p('level_z'))
        self._static = StaticTransformBroadcaster(self)
        if not self._level_z:     # else odom -> camera_init is sent with every LIO message (below)
            self._static.sendTransform(_tf(self.get_clock().now().to_msg(), self._odom_frame, self._lio_frame, self._mount))
        self._tf = TransformBroadcaster(self)
        self._pub = self.create_publisher(Odometry, 'odom', 20)
        self._reset_pub = self.create_publisher(String, 'robot/odom_reset', 10)   # the demo CLI prints it
        self._event = EventPublisher(self, 'lio_odom')   # telemetry/event `lio_reset`
        self.create_subscription(Odometry, p('lio_topic'), self._on_lio, 20)
        if p('imu_topic'):
            self.create_subscription(Imu, p('imu_topic'), self._on_imu, QoSProfile(depth=400, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
        self._level_clouds = []
        self._level_sub = None
        self._level_manual = False   # the running measurement was asked for (robot/level_floor), not the start-up one
        self._cloud_topic = p('cloud_topic')
        self._level_n = int(p('auto_level_scans'))
        self._level_lim = (float(p('auto_level_max_dev_deg')), float(p('auto_level_max_dz_m')))
        self._level_offset = np.array([float(v) for v in p('cloud_in_imu')])
        self._level_pub = self.create_publisher(String, 'robot/floor_level', 10)   # the demo CLI prints it
        self.create_service(Trigger, 'robot/level_floor', self._on_level_request)
        if p('auto_level') and self._cloud_topic:
            self._start_level(manual=False)
        self.get_logger().info(f'lio_odom: {p("lio_topic")} -> {self._odom_frame} -> {self._base_frame}')

    def _log_restart(self, before, after, gap, moved):
        bridged = ('' if moved is None else
                   f', bridged {math.hypot(moved[0], moved[1]):.2f} m / {math.degrees(moved[2]):.0f} deg (IMU turn, last velocity)')
        line = (f'{time.strftime("%H:%M:%S")} restart {self._stitch.resets}: last pose ({before[0]:.2f}, {before[1]:.2f}, '
                f'{math.degrees(before[2]):.0f} deg), {gap:.2f} s since the previous LIO message, continues from '
                f'({after[0]:.2f}, {after[1]:.2f}, {math.degrees(after[2]):.0f} deg){bridged}')
        self.get_logger().warn(f'LIO restarted at its origin: {line}')
        self._reset_pub.publish(String(data=line))
        self._event('lio_reset', n=self._stitch.resets, gap_s=round(gap, 3),
                    before=[round(before[0], 2), round(before[1], 2), round(math.degrees(before[2]), 1)],
                    after=[round(after[0], 2), round(after[1], 2), round(math.degrees(after[2]), 1)],
                    bridged=None if moved is None else [round(math.hypot(moved[0], moved[1]), 2),
                                                       round(math.degrees(moved[2]), 1)])
        if self._reset_log:
            try:
                with open(self._reset_log, 'a') as f:
                    f.write(line + '\n')
            except OSError as e:
                self.get_logger().warn(f'cannot write {self._reset_log}: {e}')

    def _start_level(self, manual: bool):
        self._level_clouds, self._level_manual = [], manual
        self._level_sub = self.create_subscription(PointCloud2, self._cloud_topic, self._on_cloud, qos_profile_sensor_data)

    def _on_level_request(self, _req, res):
        if not self._cloud_topic:
            res.success, res.message = False, 'no raw cloud to find the floor in (cloud_topic unset: FAST-LIO?)'
        elif self._level_sub is not None:
            res.success, res.message = False, 'a floor measurement is already running'
        else:
            self._start_level(manual=True)
            res.success, res.message = True, f'measuring the floor in the next {self._level_n} scans (robot standing still)'
        return res

    def _level_report(self, line: str, ok: bool):
        (self.get_logger().info if ok else self.get_logger().warn)(line)
        if self._level_manual:
            self._level_pub.publish(String(data=line))

    def _on_cloud(self, msg: PointCloud2):
        if self._level_sub is None:
            return
        pc = cloud_array(msg.fields, msg.point_step, bytes(msg.data))
        xyz = np.stack([pc['x'], pc['y'], pc['z']], axis=1).astype(np.float64)
        self._level_clouds.append(xyz[np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) > 0.1)] + self._level_offset)
        if len(self._level_clouds) < self._level_n:
            return
        self.destroy_subscription(self._level_sub)
        self._level_sub = None
        points, self._level_clouds = np.concatenate(self._level_clouds), []
        cfg = self._mount_cfg
        try:
            mount, info = level_mount(points, cfg, *self._level_lim)
        except ValueError as e:
            self._level_report(f'floor level: {e}; keeping the current mount', False)
            return
        new = mount_transform(mount)
        if self._level_manual and self._t_ci_b is not None:
            # mid-run: the IMU is no longer at the LIO origin, so move the origin under it (base pose unchanged)
            self._ci = relevel_origin(self._ci, self._t_ci_b, self._mount, new)
        else:
            self._ci = new
        self._mount = new
        if not self._level_z:
            self._static.sendTransform(_tf(msg.header.stamp, self._odom_frame, self._lio_frame,
                                           planar_matrix(self._stitch.offset) @ self._ci))
        self._level_report(
            f'floor level ({info["floor_columns"]} columns): height {mount[2]:.3f} m, roll '
            f'{math.degrees(mount[3]):.2f}, pitch {math.degrees(mount[4]):.2f} deg (imu_in_base: {cfg[2]:.3f} m, '
            f'{math.degrees(cfg[3]):.2f}, {math.degrees(cfg[4]):.2f}; {info["tilt_change_deg"]:.2f} deg apart)', True)

    def _on_imu(self, msg: Imu):
        w = msg.angular_velocity
        self._bridge.add_rate(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                              yaw_rate_in_base((w.x, w.y, w.z), self._mount[:3, :3]))

    def _on_lio(self, msg: Odometry):
        now = time.monotonic()
        gap = 0.0 if self._last_rx is None else now - self._last_rx
        self._last_rx = now
        before = self._prev[1] if self._prev is not None else (0.0, 0.0, 0.0)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t_ci_b = transform(quat_to_matrix(q.x, q.y, q.z, q.w), (p.x, p.y, p.z))
        self._t_ci_b = t_ci_b
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        moved = []

        def bridge():
            if self._prev is None:
                return (0.0, 0.0, 0.0)
            moved.append(self._bridge.motion(self._prev[0], t, self._twist))
            return moved[-1]
        (x, y, yaw), restarted = self._stitch.update(
            flatten(self._ci @ t_ci_b @ np.linalg.inv(self._mount)), bridge)
        if restarted:
            self._ci = self._mount   # the new origin is the IMU where it restarted (as at start-up)
            # the LIO's new origin, camera_init, now sits at the stitch offset in odom
            if not self._level_z:
                self._static.sendTransform(_tf(msg.header.stamp, self._odom_frame, self._lio_frame,
                                               planar_matrix(self._stitch.offset) @ self._ci))
            self._log_restart(before, (x, y, yaw), gap, moved[0] if moved else None)
        if self._prev is not None:
            raw = planar_twist(self._prev[1], (x, y, yaw), t - self._prev[0])
            self._twist = tuple(self._alpha * a + (1 - self._alpha) * b for a, b in zip(raw, self._twist))
        self._prev = (t, (x, y, yaw))

        if self._level_z:
            t_odom_ci = level_to_mount_height(planar_matrix(self._stitch.offset) @ self._ci, t_ci_b, self._mount[2, 3])
            self._tf.sendTransform(_tf(msg.header.stamp, self._odom_frame, self._lio_frame, t_odom_ci))
        flat = transform(np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]),
                         (x, y, 0.0))
        self._tf.sendTransform(_tf(msg.header.stamp, self._odom_frame, self._base_frame, flat))
        if self._base_link_frame:
            origin=(t_odom_ci if self._level_z else planar_matrix(self._stitch.offset) @ self._ci)
            relative=np.linalg.inv(flat) @ origin @ t_ci_b
            self._tf.sendTransform(_tf(msg.header.stamp,self._base_frame,self._base_link_frame,relative))
        out = Odometry()
        out.header.stamp, out.header.frame_id, out.child_frame_id = msg.header.stamp, self._odom_frame, self._base_frame
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.angular.z = self._twist
        self._pub.publish(out)


def main(args=None):
    # Keep middleware teardown on the spinning thread, including ROS launch SIGINT.
    import signal
    from rclpy.signals import SignalHandlerOptions
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = LioOdom()
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
