"""Watches how well /scan fits /map at the pose localisation believes (TF map -> base_footprint), once per `period_s`,
on the last `scans` scans: the same score initial_pose.py uses at start-up (fraction of points within `fine_radius_m` of a
wall), published on `localization/fit` (Float32). When it stays below `lost_fit` for `lost_s` s the state goes to lost
(`localization/status`, String 'lost: ...' / 'found: ...', which the demo CLI prints) and with `relocalize:=true` the
same grid search as at start-up runs around the current pose (`search_radius_m`, all headings) and a clear winner
(>= `min_fit`, not ambiguous) is published on /initialpose. Off by default: nothing holds the robot while it searches,
and scans taken while it walks or turns are smeared, so a pose published mid-walk can be wrong.

By hand: the service `localization/relocalize` (rcpt_msgs/Relocalize, the demo CLI's `/relocalize [radius_m]`) runs the same
search once, now, on the latest scans, lost or not and whatever `relocalize` says; radius `manual_radius_m` (2 m) unless
given. Stop the robot first (say "stop") and let it stand still for a second.

Halt: separately, when the rolling mean of the fit over `halt_window_s` is below `halt_fit` (0.10) `localization/halt` (Bool,
latched) goes True: g1_bridge stops moving the robot and nav2_escort aborts the escort / refuses new ones, until the mean is
`resume_fit` (0.25) again (loss_detector.FitAverage). `halt_fit: 0` disables it.

telemetry/event (source localization_watch): `lost`, `found`, `halt`, `halt_released` (pose, fit, mean fit) and
`relocalised` / `relocalise_failed` (the search's result)."""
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
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from rcpt_common.events import EventPublisher
from rcpt_msgs.srv import Relocalize

from .initial_pose import _yaw
from .lio_odom_math import quat_to_matrix
from .loss_detector import FitAverage, LossDetector
from .pose_search import FitScorer, GridMap, choose, search


class LocalizationWatch(Node):
    def __init__(self):
        super().__init__('localization_watch')
        for name, default in [('map_frame', 'map'), ('base_frame', 'base_footprint'), ('scans', 3), ('period_s', 1.0),
                              ('lost_fit', 0.4), ('ok_fit', 0.5), ('lost_s', 3.0), ('fine_radius_m', 0.10),
                              ('coarse_radius_m', 0.25), ('max_range_m', 20.0), ('relocalize', False), ('simulation_supervision', False),
                              ('relocalize_only_halted', False), ('max_scan_age_s', 0.0),
                              ('min_fit', 0.6), ('margin', 0.1), ('search_radius_m', 1.0), ('xy_step_m', 0.1),
                              ('yaw_step_deg', 3.0), ('retry_s', 10.0), ('halt_fit', 0.10), ('resume_fit', 0.25),
                              ('halt_window_s', 3.0), ('halt_min_samples', 3), ('manual_radius_m', 2.0)]:
            self.declare_parameter(name, default)
        self.p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.detector = LossDetector(float(self.p('lost_fit')), float(self.p('ok_fit')), float(self.p('lost_s')))
        self.halt = FitAverage(float(self.p('halt_fit')), float(self.p('resume_fit')), float(self.p('halt_window_s')),
                               int(self.p('halt_min_samples')))
        self.scans, self.fine, self.coarse = [], None, None
        self._next_search = 0.0
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self._fit_pub = self.create_publisher(Float32, 'localization/fit', 10)
        self._status_pub = self.create_publisher(String, 'localization/status', 10)
        self._pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        self._halt_pub = self.create_publisher(Bool, 'localization/halt', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self._halt_pub.publish(Bool(data=False))
        self._event = EventPublisher(self, 'localization_watch')
        self.create_timer(float(self.p('period_s')), self._tick)
        self.create_service(Relocalize, 'localization/relocalize', self._on_relocalize)

    def _on_map(self, msg):
        grid = GridMap(np.asarray(msg.data, dtype=int).reshape(msg.info.height, msg.info.width), msg.info.resolution,
                       msg.info.origin.position.x, msg.info.origin.position.y)
        self.fine, self.coarse = FitScorer(grid, self.p('fine_radius_m')), FitScorer(grid, self.p('coarse_radius_m'))

    def _on_scan(self, msg):
        self.scans = (self.scans + [msg])[-int(self.p('scans')):]

    def _points_in_base(self, scan):
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, self.p('max_range_m')))
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())])
        t = self.tf.lookup_transform(self.p('base_frame'), scan.header.frame_id, Time.from_msg(scan.header.stamp),
                                     Duration(seconds=0.2)).transform
        rot = quat_to_matrix(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
        return (rot @ pts)[:2].T + [t.translation.x, t.translation.y]

    def _current(self):
        """(scan points in the base frame, believed pose in the map), or (None, why not)."""
        if self.fine is None or len(self.scans) < int(self.p('scans')):
            return None, 'no map or not enough scans yet'
        age=float(self.p('max_scan_age_s'))
        if age>0 and any(not 0<=(self.get_clock().now().nanoseconds-(s.header.stamp.sec*10**9+s.header.stamp.nanosec))/1e9<=age for s in self.scans):
            return None,'stale measured scans'
        try:
            pts = np.concatenate([self._points_in_base(s) for s in self.scans])
            t = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time(), Duration(seconds=0.2)).transform
        except Exception as e:   # TF not there yet / too old
            return None, f'no TF: {e}'
        if len(pts) == 0:   # a scan without a single return (nan fit): no data, neither a good nor a bad fit
            return None, 'the scans have no returns'
        return pts, (t.translation.x, t.translation.y, _yaw(t.rotation))

    def _on_relocalize(self, req, res):
        pts, here = self._current()
        if pts is None:
            res.success, res.message = False, f'no search: {here}'
            return res
        radius = float(req.radius_m) if req.radius_m > 0 else float(self.p('manual_radius_m'))
        fit = self.fine.score(pts, here)
        self.get_logger().warn(f'relocalisation asked for at ({here[0]:.2f}, {here[1]:.2f}, '
                               f'{math.degrees(here[2]):.0f} deg), fit {fit:.0%}: searching within {radius} m')
        res.success, res.message = self._relocalize(pts, here, radius)
        res.message = f'fit was {fit:.0%}; {res.message}'
        return res

    def _tick(self):
        pts, here = self._current()
        if pts is None:
            if here == 'the scans have no returns':
                self.get_logger().warn('the scans have no returns: no fit', throttle_duration_sec=10.0)
            return
        fit = self.fine.score(pts, here)
        self._fit_pub.publish(Float32(data=float(fit)))
        now = self.get_clock().now().nanoseconds/1e9 if self.p('simulation_supervision') else time.monotonic()
        event = self.detector.update(fit, now)
        where = f'({here[0]:.2f}, {here[1]:.2f}, {math.degrees(here[2]):.0f} deg), fit {fit:.0%}'
        pose = [round(here[0], 2), round(here[1], 2), round(math.degrees(here[2]), 1)]
        if event in ('lost', 'found'):
            self._event(event, pose=pose, fit=round(float(fit), 3))
        if event == 'lost':
            self.get_logger().warn(f'localisation lost at {where}')
            self._status_pub.publish(String(data=f'lost: {where}'))
        elif event == 'found':
            self.get_logger().info(f'localisation found again at {where}')
            self._status_pub.publish(String(data=f'found: {where}'))
        if float(self.p('halt_fit')) > 0:
            change = self.halt.update(fit, now)
            if change:
                self._halt_pub.publish(Bool(data=self.halt.halted))
                self._event('halt' if change == 'halt' else 'halt_released', pose=pose, fit=round(float(fit), 3),
                            mean_fit=round(float(self.halt.mean), 3), window_s=float(self.p('halt_window_s')))
                if change == 'halt':
                    self.get_logger().error(f'HALT: mean fit {self.halt.mean:.0%} over {self.p("halt_window_s")} s, '
                                            f'robot stopped, escorts refused ({where})')
                    self._status_pub.publish(String(data=f'halt: mean fit {self.halt.mean:.0%}, {where}'))
                else:
                    self.get_logger().warn(f'halt released: mean fit {self.halt.mean:.0%} ({where})')
                    self._status_pub.publish(String(data=f'resumed: {where}'))
        if (self.detector.lost and self.p('relocalize') and now >= self._next_search
                and (not self.p('relocalize_only_halted') or self.halt.halted)):
            self._next_search = now + float(self.p('retry_s'))
            self._relocalize(pts, here)

    def _relocalize(self, pts, here, radius: float | None = None) -> tuple[bool, str]:
        log = self.get_logger()
        t0 = time.monotonic()
        radius = float(self.p('search_radius_m')) if radius is None else radius
        cands = search(pts, here, self.fine, self.coarse, radius=radius,
                       xy_step=float(self.p('xy_step_m')), yaw_step=math.radians(float(self.p('yaw_step_deg'))))
        best, why = choose(cands, float(self.p('min_fit')), float(self.p('margin')))
        if best is None:
            log.error(f'relocalisation found no pose ({why})')
            self._event('relocalise_failed', why=str(why), radius_m=radius,
                        from_pose=[round(here[0], 2), round(here[1], 2), round(math.degrees(here[2]), 1)])
            self._status_pub.publish(String(data=f'search failed: {why}'))
            return False, f'no pose published ({why})'
        b = best.pose
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.p('map_frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = b[0], b[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(b[2] / 2), math.cos(b[2] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2
        cov[35] = math.radians(3) ** 2
        msg.pose.covariance = cov
        self._pose_pub.publish(msg)
        text = (f'relocalised to ({b[0]:.2f}, {b[1]:.2f}, {math.degrees(b[2]):.0f} deg), fit {best.fit:.0%}, '
                f'search {time.monotonic() - t0:.1f} s')
        log.warn(text)
        self._status_pub.publish(String(data=text))
        self._event('relocalised', pose=[round(b[0], 2), round(b[1], 2), round(math.degrees(b[2]), 1)],
                    fit=round(float(best.fit), 3), radius_m=radius, search_s=round(time.monotonic() - t0, 2),
                    from_pose=[round(here[0], 2), round(here[1], 2), round(math.degrees(here[2]), 1)])
        return True, text


from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.executors import ExternalShutdownException

def main(args=None):
    rclpy.init(args=args)
    node = LocalizationWatch()
    try:
        rclpy.spin(node)
    except _rclpy.RCLError as exc:
        # Humble can invalidate a wait set while SIGINT shuts down the context.
        if rclpy.ok() or 'context is not valid' not in str(exc):
            raise
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
