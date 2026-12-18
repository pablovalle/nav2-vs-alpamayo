"""People tracking and the decision to wait for them (logic in people_tracker.py and yield_rule.py).

/scan + /map (the static map, latched) + TF map -> scan frame -> tracks of things the map lacks; with Nav2's current
plan (/plan) and the robot's pose -> `people/yield` (latched Bool: True = stop and wait, nav2_escort cancels its Nav2
goal and resends it once False) and `people/excuse_me` (Empty, once per standoff: the dialogue says "Con permiso").
`people/markers` shows the tracks (red = the robot waits for them, orange = moving, grey = standing).
Decisions are logged with their reason, and go to telemetry/event: `wait` / `go_on` (reason, the people waited for with
their closest approach), `excuse_me`, and `tracks` (every confirmed track, at most every `event_period_s`, and once when
the last one goes)."""
import math
from collections import deque

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA, Empty
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from rcpt_common.events import EventPublisher

from .people_tracker import StaticMap, Tracker, TrackerParams, people_from_scan
from .yield_rule import Person, YieldGate, YieldParams, conflicts, path_from

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class PeopleTrackerNode(Node):
    def __init__(self):
        super().__init__('people_tracker')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('enabled', True)          # False: track and show, never ask the robot to wait
        self.declare_parameter('clear_m', YieldParams.clear_m)
        self.declare_parameter('horizon_s', YieldParams.horizon_s)
        self.declare_parameter('cruise_mps', YieldParams.cruise_mps)
        self.declare_parameter('resume_s', YieldParams.resume_s)
        self.declare_parameter('max_wait_s', YieldParams.max_wait_s)
        self.declare_parameter('static_margin_m', TrackerParams.static_margin_m)
        self.declare_parameter('event_period_s', 1.0)    # `tracks` events at most this often
        self._timed_scans = self.declare_parameter('require_scan_tf', False).value
        self._scan_age_s = float(self.declare_parameter('scan_stamp_timeout_s', .5).value)
        if not math.isfinite(self._scan_age_s) or self._scan_age_s <= 0:
            raise ValueError('scan_stamp_timeout_s must be positive')
        self._scan_pending = deque()
        self._last_scan_ns = None
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._frame, self._base = p('map_frame'), p('base_frame')
        self._tracker_params = TrackerParams(static_margin_m=float(p('static_margin_m')))
        self._tracker = Tracker(self._tracker_params)
        self._gate = YieldGate(YieldParams(clear_m=float(p('clear_m')), horizon_s=float(p('horizon_s')),
                                           cruise_mps=float(p('cruise_mps')), resume_s=float(p('resume_s')),
                                           max_wait_s=float(p('max_wait_s'))))
        self._static = None
        self._plan = []
        self._waiting = None
        self._event = EventPublisher(self, 'people_tracker')
        self._next_tracks_event, self._had_tracks = 0.0, False
        self._conflicts = []
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._yield_pub = self.create_publisher(Bool, 'people/yield', LATCHED)
        self._excuse_pub = self.create_publisher(Empty, 'people/excuse_me', 10)
        self._markers = self.create_publisher(MarkerArray, 'people/markers', 10)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, LATCHED)
        self.create_subscription(Path, 'plan', self._on_plan, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        if self._timed_scans:self.create_timer(.02,self._drain_timed_scans)
        self._publish_wait(False, 'start')
        self.get_logger().info('people tracker ready' + ('' if p('enabled') else ' (waiting disabled)'))

    def _on_map(self, msg: OccupancyGrid):
        info = msg.info
        if abs(_yaw(info.origin.orientation)) > 1e-3:
            self.get_logger().warn('map origin is rotated: static rejection assumes yaw 0')
        self._static = StaticMap(msg.data, info.width, info.height, info.resolution,
                                 (info.origin.position.x, info.origin.position.y), self._tracker_params.static_margin_m)
        self.get_logger().info(f'static map {info.width} x {info.height} at {info.resolution} m')

    def _on_plan(self, msg: Path):
        if msg.header.frame_id and msg.header.frame_id != self._frame:
            return
        self._plan = [(q.pose.position.x, q.pose.position.y) for q in msg.poses]

    def _lookup(self, frame, stamp):
        try:
            tf = self._tf.lookup_transform(self._frame, frame, stamp, timeout=Duration(seconds=0.05))
        except Exception:  # noqa: BLE001 - not at that stamp: take the latest
            if self._timed_scans:return None
            try:
                tf = self._tf.lookup_transform(self._frame, frame, Time())
            except Exception:  # noqa: BLE001 - no transform yet
                return None
        t = tf.transform
        return t.translation.x, t.translation.y, _yaw(t.rotation)

    def _on_scan(self, msg: LaserScan):
        if self._timed_scans:
            self._scan_pending.append(msg)
        else:self._consume_scan(msg)

    def _drain_timed_scans(self):
        now=self.get_clock().now().nanoseconds
        expired=processed=False
        while self._scan_pending:
            msg=self._scan_pending[0];stamp=Time.from_msg(msg.header.stamp)
            if now-stamp.nanoseconds > self._scan_age_s*1e9:
                self._scan_pending.popleft();expired=True;continue
            if not all(self._tf.can_transform(self._frame,frame,stamp)
                       for frame in (msg.header.frame_id,self._base)):break
            self._scan_pending.popleft();self._consume_scan(msg)
            self._last_scan_ns=stamp.nanoseconds
            processed=True
        if not processed and (expired or (self._last_scan_ns is not None and now-self._last_scan_ns>self._scan_age_s*1e9)):
            self._publish_wait(True,'scan transform timeout')

    def _consume_scan(self, msg: LaserScan):
        stamp = Time.from_msg(msg.header.stamp)
        sensor = self._lookup(msg.header.frame_id, stamp)
        robot = self._lookup(self._base, stamp)
        if sensor is None or robot is None:
            return
        t = stamp.nanoseconds * 1e-9
        tracks = people_from_scan(self._tracker, self._static, t, msg.ranges, msg.angle_min, msg.angle_increment,
                                  sensor)
        people = [Person(tr.id, tr.position, tr.velocity, tr.moving) for tr in tracks]
        decision = self._gate.update(t, people, robot[:2], robot[2], self._plan)
        found = conflicts(people, robot[:2], robot[2], path_from(self._plan, robot[:2]), self._gate.p) if self._plan else []
        self._conflicts = [{'id': c[0].id, 'distance_m': round(c[1], 2), 'in_s': round(c[2], 1)} for c in found]
        if decision.excuse_me:
            self._excuse_pub.publish(Empty())
            self.get_logger().info('standoff: asking to pass')
            self._event('excuse_me', robot=[round(v, 2) for v in robot])
        enabled = bool(self.get_parameter('enabled').value)
        self._publish_wait(decision.wait and enabled, decision.reason, robot)
        self._show(tracks, {c[0].id for c in found}, msg.header.stamp)
        self._tracks_event(t, tracks, robot)

    def _tracks_event(self, t, tracks, robot):
        if not tracks and not self._had_tracks:
            return
        if tracks and t < self._next_tracks_event:
            return
        self._next_tracks_event = t + float(self.get_parameter('event_period_s').value)
        self._had_tracks = bool(tracks)
        self._event('tracks', robot=[round(v, 2) for v in robot], tracks=[
            {'id': tr.id, 'x': round(tr.position[0], 2), 'y': round(tr.position[1], 2), 'vx': round(tr.velocity[0], 2),
             'vy': round(tr.velocity[1], 2), 'moving': tr.moving, 'hits': tr.hits} for tr in tracks])

    def _publish_wait(self, wait: bool, reason: str, robot=None):
        if wait != self._waiting:
            self._waiting = wait
            self._yield_pub.publish(Bool(data=wait))
            if reason != 'start':
                self.get_logger().info(('waiting: ' if wait else 'going on: ') + reason)
                self._event('wait' if wait else 'go_on', reason=reason, people=self._conflicts,
                            robot=None if robot is None else [round(v, 2) for v in robot],
                            enabled=bool(self.get_parameter('enabled').value))

    def _show(self, tracks, waited, stamp):
        out = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        for tr in tracks:
            colour = (ColorRGBA(r=0.9, g=0.1, b=0.1, a=0.9) if tr.id in waited else
                      ColorRGBA(r=1.0, g=0.6, b=0.0, a=0.9) if tr.moving else ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.7))
            body = Marker(type=Marker.CYLINDER, action=Marker.ADD, id=2 * tr.id, color=colour)
            body.header.frame_id, body.header.stamp, body.ns = self._frame, stamp, 'people'
            body.pose.position.x, body.pose.position.y, body.pose.position.z = *tr.position, 0.8
            body.pose.orientation.w = 1.0
            body.scale.x, body.scale.y, body.scale.z = 0.46, 0.46, 1.6
            out.markers.append(body)
            if tr.speed > 0.1:
                arrow = Marker(type=Marker.ARROW, action=Marker.ADD, id=2 * tr.id + 1, color=colour)
                arrow.header.frame_id, arrow.header.stamp, arrow.ns = self._frame, stamp, 'people'
                arrow.points = [Point(x=tr.position[0], y=tr.position[1], z=1.0),
                                Point(x=tr.position[0] + tr.velocity[0], y=tr.position[1] + tr.velocity[1], z=1.0)]
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.05, 0.12, 0.12
                out.markers.append(arrow)
        self._markers.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PeopleTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
