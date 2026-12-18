"""The G1's own state estimate (/odommodestate, unitree_go/SportModeState, ~500 Hz) -> nav_msgs/Odometry on /leg_odom
for an odometry filter (robot_localization): the body-frame velocity (vx, vy) averaged over `average_s`, and the yaw
rate from the robot IMU's yaw (`imu_state.rpy`) over the same window, with their covariances. Not `yaw_speed`: on the
2026-10-28 outback2 walk it integrated to 332 deg where the IMU yaw and FAST-LIO turned 387-389 deg. The pose fields
hold a dead-reckoned pose (that velocity + the robot IMU's yaw, relative to the first message) for offline comparison
only: fuse the twist, not the pose, and the robot's own `position` (about half the real distance on 2026-10-28) not at
all. No TF is published. Stamps are the receipt time: the
message's own stamp is always zero. Maths in leg_odom_math.py."""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from .leg_odom_math import DeadReckoning, VelocityWindow, twist_covariance, wrap

try:
    from unitree_go.msg import SportModeState
except ImportError:  # the plain dev boxes without the Unitree base image
    SportModeState = None


class LegOdom(Node):
    def __init__(self):
        super().__init__('leg_odom')
        self.declare_parameter('input_topic', '/odommodestate')
        self.declare_parameter('output_topic', '/leg_odom')
        self.declare_parameter('frame_id', 'leg_odom')          # the dead-reckoned pose's frame (not in the TF tree)
        self.declare_parameter('child_frame_id', 'base_footprint')
        self.declare_parameter('average_s', 0.1)                # window the velocity is averaged over (10 Hz out)
        self.declare_parameter('velocity_std', 0.1)             # m/s, of one averaged vx / vy
        self.declare_parameter('yaw_rate_std', 0.05)            # rad/s, of one window's IMU yaw rate
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        if SportModeState is None:
            raise RuntimeError('unitree_go messages not found: source the Unitree workspace (receptionist box / robot image)')
        self._frame, self._child = p('frame_id'), p('child_frame_id')
        self._window = VelocityWindow(float(p('average_s')))
        self._dr = DeadReckoning()
        self._prev = None        # (t, yaw) of the previous output
        self._cov = twist_covariance(float(p('velocity_std')) ** 2, float(p('yaw_rate_std')) ** 2)
        self._pub = self.create_publisher(Odometry, p('output_topic'), 20)
        # BEST_EFFORT matches the robot's RELIABLE publisher too; 500 Hz, so a deep queue
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(SportModeState, p('input_topic'), self._on_state, qos)
        self.get_logger().info(f'leg_odom: {p("input_topic")} -> {p("output_topic")} (twist in {self._child})')

    def _on_state(self, msg):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        out = self._window.add(t, float(msg.velocity[0]), float(msg.velocity[1]), float(msg.yaw_speed))
        if out is None:
            return
        (vx, vy, _), _ = out
        x, y, yaw = self._dr.update(t, vx, vy, float(msg.imu_state.rpy[2]))
        wz = 0.0 if self._prev is None or t <= self._prev[0] else wrap(yaw - self._prev[1]) / (t - self._prev[0])
        self._prev = (t, yaw)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now.to_msg(), self._frame, self._child
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        odom.pose.covariance = [1e6 if i == j else 0.0 for i in range(6) for j in range(6)]   # not for fusing
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = vx, vy, wz
        odom.twist.covariance = self._cov
        self._pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = LegOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
