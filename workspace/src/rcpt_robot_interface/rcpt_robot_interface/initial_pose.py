"""Sets the start pose when localisation started from the wrong one (slam_toolbox in localisation mode does not recover).

Once, at start-up, with the robot standing still: takes a few /scan messages, measures how well they fit /map at the
pose localisation believes (TF map -> base_footprint). Below `accept_fit` it searches x, y within `search_radius_m`
and all headings (pose_search.py) and publishes the best pose on /initialpose, unless that fits badly (< `min_fit`, 0.6:
on the main floor the true pose fitted 67-72 % and a wrong one 26-41 %, so 0.7 refused a good pose) or
a clearly different pose fits almost as well (ambiguous: then it only warns). Then it re-checks the fit and exits.
Also runs by hand while the robot stands still: `ros2 run rcpt_robot_interface initial_pose_node`.
On 2026-11-05 the robot started on the lab's start spot but turned 54 and -66 deg: fits 44 % and 33 % at 10 cm, 89 %
and 76 % at the poses found this way."""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .lio_odom_math import quat_to_matrix
from .pose_search import FitScorer, GridMap, choose, search


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class InitialPose(Node):
    def __init__(self):
        super().__init__('initial_pose')
        for name, default in [('map_frame', 'map'), ('base_frame', 'base_footprint'), ('scans', 3),
                              ('wait_s', 120.0), ('accept_fit', 0.6), ('min_fit', 0.6), ('margin', 0.1),
                              ('search_radius_m', 1.0), ('xy_step_m', 0.1), ('yaw_step_deg', 3.0),
                              ('fine_radius_m', 0.10), ('coarse_radius_m', 0.25), ('settle_s', 4.0),
                              ('max_range_m', 20.0), ('scan_settle_s', 5.0)]:
            self.declare_parameter(name, default)
        self.p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map = None
        self.scans = []
        self.first_scan = None   # monotonic time of the first scan
        self.create_subscription(OccupancyGrid, 'map', self._on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def _on_map(self, msg):
        self.map = msg

    def _on_scan(self, msg):
        # the first scans after the LIO starts are not usable yet (seen on a replay: 32 % fit at the right pose
        # 0.8 s after RKO-LIO's first scan), so only scans from `scan_settle_s` after the first one count
        now = time.monotonic()
        if self.first_scan is None:
            self.first_scan = now
        if now - self.first_scan >= self.p('scan_settle_s'):
            self.scans = (self.scans + [msg])[-int(self.p('scans')):]

    def _spin_until(self, ready, timeout_s) -> bool:
        end = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < end:
            if ready():
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return ready()

    def _points_in_base(self, scan: LaserScan) -> np.ndarray:
        """The scan's returns as (N, 2) points in the base frame."""
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, self.p('max_range_m')))
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())])
        t = self.tf.lookup_transform(self.p('base_frame'), scan.header.frame_id, Time.from_msg(scan.header.stamp),
                                     Duration(seconds=1.0)).transform
        rot = quat_to_matrix(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
        return (rot @ pts)[:2].T + [t.translation.x, t.translation.y]

    def _pose_in_map(self) -> tuple[float, float, float]:
        t = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time(), Duration(seconds=1.0)).transform
        return t.translation.x, t.translation.y, _yaw(t.rotation)

    def _tf_ready(self) -> bool:
        return bool(self.scans) and self.tf.can_transform(self.p('map_frame'), self.p('base_frame'), Time()) and \
            self.tf.can_transform(self.p('base_frame'), self.scans[-1].header.frame_id, Time())

    def _publish(self, pose):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.p('map_frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2
        cov[35] = math.radians(3) ** 2
        msg.pose.covariance = cov
        self._spin_until(lambda: self.pub.get_subscription_count() > 0, 5.0)
        self.pub.publish(msg)

    def run(self) -> bool:
        log = self.get_logger()
        n = int(self.p('scans'))
        if not self._spin_until(lambda: self.map is not None and len(self.scans) >= n and self._tf_ready(),
                                float(self.p('wait_s'))):
            log.error(f'no map, {n} scans and TF {self.p("map_frame")} -> {self.p("base_frame")} within '
                      f'{self.p("wait_s")} s')
            return False
        m = self.map
        grid = GridMap(np.asarray(m.data, dtype=int).reshape(m.info.height, m.info.width), m.info.resolution,
                       m.info.origin.position.x, m.info.origin.position.y)
        fine, coarse = FitScorer(grid, self.p('fine_radius_m')), FitScorer(grid, self.p('coarse_radius_m'))
        pts = np.concatenate([self._points_in_base(s) for s in self.scans])
        here = self._pose_in_map()
        fit = fine.score(pts, here)
        where = f'({here[0]:.2f}, {here[1]:.2f}, {math.degrees(here[2]):.0f} deg)'
        if fit >= self.p('accept_fit'):
            log.info(f'start pose {where} fits the map: {fit:.0%} of the scan within {self.p("fine_radius_m")} m')
            return True
        log.warn(f'start pose {where} fits poorly ({fit:.0%}): searching within {self.p("search_radius_m")} m, '
                 'all headings')
        t0 = time.monotonic()
        cands = search(pts, here, fine, coarse, radius=float(self.p('search_radius_m')),
                       xy_step=float(self.p('xy_step_m')), yaw_step=math.radians(float(self.p('yaw_step_deg'))))
        best, why = choose(cands, float(self.p('min_fit')), float(self.p('margin')))
        if best is None:
            log.error(f'no start pose set ({why}): set it by hand on /initialpose')
            return False
        b = best.pose
        log.info(f'found ({b[0]:.2f}, {b[1]:.2f}, {math.degrees(b[2]):.0f} deg), fit {best.fit:.0%}, in '
                 f'{time.monotonic() - t0:.1f} s: publishing it on /initialpose')
        self._publish(b)
        self.scans = []
        self._spin_until(lambda: False, float(self.p('settle_s')))
        if not self._spin_until(lambda: len(self.scans) >= n, 5.0):
            log.warn('no scans after publishing the pose: fit not re-checked')
            return True
        pts = np.concatenate([self._points_in_base(s) for s in self.scans])
        here = self._pose_in_map()
        fit = fine.score(pts, here)
        (log.info if fit >= self.p('accept_fit') else log.error)(
            f'localisation now at ({here[0]:.2f}, {here[1]:.2f}, {math.degrees(here[2]):.0f} deg), fit {fit:.0%}')
        return fit >= self.p('accept_fit')


def main(args=None):
    rclpy.init(args=args)
    node = InitialPose()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
