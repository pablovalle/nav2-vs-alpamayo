"""Feeds the LiDAR-inertial odometry (RKO-LIO or FAST-LIO) from the G1's own LiDAR topics. On the G1 the MID-360
is published by Unitree's software as /utlidar/cloud_livox_mid360 (PointCloud2) and /utlidar/imu_livox_mid360 (Imu),
stamped with the robot's clock, which runs ~17 min off the PC's (findings from g1_control's lidar_navi). This relay:
  - subscribes BEST_EFFORT: a RELIABLE subscriber lets the robot's publisher stall the stream for 9-11 s when the
    PC is loaded (g1_control, known issue 4);
  - moves both streams onto the PC clock with one shared offset (ClockOffset), keeping LiDAR-IMU timing intact;
  - output `plain` (RKO-LIO): a PointCloud2 with per-point `t` in seconds on /lidar/points and the IMU in m/s^2 on
    /lidar/imu (the MID-360 reports g), as eval/lio/to_pc2_bag.py writes for offline runs;
    output `custom` (FAST-LIO): livox_ros_driver2/CustomMsg (per-point offset_time) on /livox/lidar, IMU (g, FAST-LIO
    normalises it) on /livox/imu.
Logs when the per-point time field changes; without one the odometry cannot de-skew (see livox_cloud.py)."""
import array

import rclpy
from livox_ros_driver2.msg import CustomMsg
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField

from .livox_cloud import (PLAIN_DTYPE, PLAIN_FIELDS, ClockOffset, cloud_array, custom_msg_cdr, to_custom_points,
                          to_plain_points)

GRAVITY = 9.80665


def _ns(stamp) -> int:
    return stamp.sec * 10**9 + stamp.nanosec


class UtlidarRelay(Node):
    def __init__(self):
        super().__init__('utlidar_relay')
        self.declare_parameter('cloud_in', '/utlidar/cloud_livox_mid360')
        self.declare_parameter('imu_in', '/utlidar/imu_livox_mid360')
        self.declare_parameter('frame_id', 'livox_frame')
        self.declare_parameter('fix_clock', True)   # false if robot and PC clocks are synchronised (chrony/PTP)
        self.declare_parameter('output', 'plain')   # plain (RKO-LIO) | custom (FAST-LIO)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._frame, self._fix_clock, self._plain = p('frame_id'), p('fix_clock'), p('output') == 'plain'
        if p('output') not in ('plain', 'custom'):
            raise ValueError(f'output must be plain or custom, not {p("output")!r}')
        self._offset = ClockOffset()
        self._time_source = None
        if self._plain:
            self._cloud_pub = self.create_publisher(PointCloud2, '/lidar/points', 10)
            self._imu_pub = self.create_publisher(Imu, '/lidar/imu', 200)
            self._fields = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in PLAIN_FIELDS]
        else:
            self._cloud_pub = self.create_publisher(CustomMsg, '/livox/lidar', 10)
            self._imu_pub = self.create_publisher(Imu, '/livox/imu', 200)
        # Separate groups so the heavier cloud callback never delays the 200 Hz IMU (g1_control fix 6).
        self.create_subscription(PointCloud2, p('cloud_in'), self._on_cloud, qos_profile_sensor_data,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        # IMU queue 400 (sensor_data's 5 until 2026-11-13): the G1 delivers its 200 Hz IMU in bursts after gaps of up to ~80 ms,
        # and with 5 the relay dropped ~23 % of the samples (replay, eval/g1/relay_timing.py), mostly in those bursts
        imu_qos = QoSProfile(depth=400, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, p('imu_in'), self._on_imu, imu_qos,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f'utlidar_relay: {p("cloud_in")} + {p("imu_in")} -> '
                               + ('/lidar/points + /lidar/imu' if self._plain else '/livox/lidar + /livox/imu'))

    def _shift(self, stamp_ns: int) -> int:
        """Robot stamp -> PC clock (unchanged while no offset is known yet or fix_clock is off)."""
        return stamp_ns + self._offset.offset_ns if self._fix_clock and self._offset.ready else stamp_ns

    def _on_imu(self, msg: Imu):
        stamp = _ns(msg.header.stamp)
        self._offset.update(self.get_clock().now().nanoseconds, stamp)   # IMU: small and frequent, best estimate
        out = self._shift(stamp)
        msg.header.stamp.sec, msg.header.stamp.nanosec = out // 10**9, out % 10**9
        msg.header.frame_id = self._frame
        if self._plain:
            a = msg.linear_acceleration
            a.x, a.y, a.z = a.x * GRAVITY, a.y * GRAVITY, a.z * GRAVITY
        self._imu_pub.publish(msg)

    def _on_cloud(self, msg: PointCloud2):
        if not self._offset.ready and self._fix_clock:
            return   # wait for the first IMU sample so the cloud and IMU get the same offset
        timebase, pts, source = to_custom_points(cloud_array(msg.fields, msg.point_step, bytes(msg.data)),
                                                 _ns(msg.header.stamp))
        if source != self._time_source:
            log = self.get_logger().info if source != 'none' else self.get_logger().warn
            log(f'cloud fields {[f.name for f in msg.fields]}; per-point time from: {source}'
                + (' (cannot de-skew)' if source == 'none' else '')
                + (f'; PC clock - robot clock = {self._offset.offset_ns * 1e-9:.3f} s' if self._fix_clock else ''))
            self._time_source = source
        stamp = self._shift(timebase)
        if not self._plain:
            self._cloud_pub.publish(custom_msg_cdr(stamp, self._frame, pts))   # serialized, no per-point objects
            return
        plain = to_plain_points(pts)
        out = PointCloud2(height=1, width=len(plain), fields=self._fields, is_bigendian=False,
                          point_step=PLAIN_DTYPE.itemsize, row_step=PLAIN_DTYPE.itemsize * len(plain), is_dense=True)
        out.header.stamp.sec, out.header.stamp.nanosec = stamp // 10**9, stamp % 10**9
        out.header.frame_id = self._frame
        out.data = array.array('B', plain.tobytes())
        self._cloud_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = UtlidarRelay()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
