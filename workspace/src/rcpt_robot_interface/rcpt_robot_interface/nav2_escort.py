"""Serves `robot/escort` (same contract as mock_robot) by sending the place's pose to Nav2's navigate_to_pose.
Works with any robot Nav2 drives: the simulator's TurtleBot3 now, the Unitree G1 once it has a cmd_vel/odom bridge.

While `localization/halt` is True (localization_watch: the scan no longer fits the map) an escort is refused, and one
under way is cancelled in Nav2 and ends as a failure ('localisation lost'). Route log: every plan the planner publishes
(`plan`) while an escort runs goes to `<route_log_dir>/routes_<time>.jsonl` (one JSON line: time, place, the robot's pose
and scan fit then, the path downsampled to `route_step_m`), with 'start' / 'end' lines for each escort.

Before each escort the global costmap's obstacle marks are cleared outside a square of +-`clear_keep_m` around the robot
(Nav2's clear_except_global_costmap; the saved map and keep-out zones are not touched): the LiDAR clears a mark only
when a beam passes through it within 8 m, so a mark left from an earlier escort that it no longer sees through (a person
who walked on behind a corner, a moved chair in another corridor) would otherwise stay until the robot came back near it. Best effort: if the service does not answer, the escort goes ahead with the old marks.

While `people/yield` is True (people_tracker: a person crossing or coming at the robot would pass within ~1 m) the Nav2
goal is cancelled and the robot waits; the escort itself stays active (the dialogue still guides), and once the way is
clear the same goal is sent again. A cancel or lost localisation during the wait ends the escort as it would while
walking. Route log: 'wait' and 'resume' lines.

telemetry/event (source nav2_escort): `start`, `cancel` (reason: visitor | localisation_lost | people, the last being a
wait), `wait`, `resend` (after a wait: how long, and why it went on: clear | wait_limit), `end` (status, message) and
`refused` (an escort that never started, with the reason); each with the place, pose and fit like the route log."""
import json
import os
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from nav2_msgs.srv import ClearCostmapExceptRegion
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformListener

from rcpt_common.events import EventPublisher
from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.action import Escort

import math

from .nav_goal import goal_for, goal_candidates, heading_error, outcome, shortest_reachable
from .route_log import plan_record, rounded_pose


class Nav2Escort(Node):
    def __init__(self):
        super().__init__('nav2_escort')
        self.declare_parameter('map_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('nav2_wait_s', 5.0)   # how long to wait for Nav2 when a goal arrives
        # Places where the robot turns to face the pose's yaw after arriving (Nav2's goal checker accepts any heading,
        # the G1 being poor at turning on the spot), by a Nav2 spin when the error is above face_tolerance_rad.
        self.declare_parameter('face_places', ['entrance'])
        self.declare_parameter('face_tolerance_rad', 0.35)
        self.declare_parameter('route_log_dir', 'telemetry_out')   # '' = no route log
        self.declare_parameter('route_step_m', 0.5)
        # clear the global costmap's obstacle marks before each escort, except within this distance of the robot (what it
        # sees now; nav2_g1.yaml marks within 3.75 m); < 0 = never clear
        self.declare_parameter('clear_keep_m', 3.75)
        # a Nav2 success further than this from the goal (map frame) is a failed escort (see nav_goal.outcome); the
        # goal checker's xy tolerance is 0.45 m (nav2_g1.yaml)
        self.declare_parameter('arrive_max_m', 1.0)
        # longest wait for people/yield to go False before going on anyway (the tracker gives up itself after its own
        # max_wait_s, 15 s; this covers a tracker that died with the latched True)
        self.declare_parameter('max_people_wait_s', 30.0)
        self._map = load_floor_map(self.get_parameter('map_file').value)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._halted = False
        self._fit = None
        self._yield = False
        self._place = None            # the escort under way (route log), None between escorts
        self._log_lock = threading.Lock()
        self._log_file = None
        self._tevent = EventPublisher(self, 'nav2_escort')
        self.create_subscription(Bool, 'localization/halt', lambda m: setattr(self, '_halted', bool(m.data)), QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Float32, 'localization/fit', lambda m: setattr(self, '_fit', float(m.data)), 10)
        self.create_subscription(Bool, 'people/yield', lambda m: setattr(self, '_yield', bool(m.data)), QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Path, 'plan', self._on_plan, 10)
        self._clear = self.create_client(ClearCostmapExceptRegion, 'global_costmap/clear_except_global_costmap',
                                         callback_group=ReentrantCallbackGroup())
        self._spin = ActionClient(self, Spin, 'spin', callback_group=ReentrantCallbackGroup())
        group = ReentrantCallbackGroup()
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=group)
        self._planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose', callback_group=group)
        # Reentrant + multi-threaded executor: execute blocks while cancel requests and Nav2 replies are handled.
        self._server = ActionServer(self, Escort, 'robot/escort', self._execute,
                                    cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.get_logger().info(f'nav2 escort ready, {len(self._map.poses)} places with poses')

    def _log(self, record):
        d = self.get_parameter('route_log_dir').value
        if not d:
            return
        with self._log_lock:
            try:
                if self._log_file is None:
                    os.makedirs(d, exist_ok=True)
                    path = os.path.join(d, time.strftime('routes_%Y%m%d-%H%M%S.jsonl'))
                    self._log_file = open(path, 'a', buffering=1)
                    self.get_logger().info(f'route log: {path}')
                self._log_file.write(json.dumps(record) + '\n')
            except OSError as e:
                self.get_logger().warn(f'route log: {e}', throttle_duration_sec=30.0)

    def _pose(self, frame=None):
        try:
            frame = frame or self.get_parameter('map_frame').value
            t = self._tf.lookup_transform(frame, 'base_footprint', rclpy.time.Time(),
                                          timeout=Duration(seconds=0.1)).transform
            q = t.rotation
            return (t.translation.x, t.translation.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        except Exception:  # noqa: BLE001 - TF not there: log the plan without a pose
            return None

    def _on_plan(self, msg):
        if self._place is None:
            return
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self._log(plan_record(self.get_clock().now().nanoseconds * 1e-9, self._place, self._pose(), self._fit, pts,
                              float(self.get_parameter('route_step_m').value), odom=self._pose('odom')))

    def _event(self, event, place, log=True, kind=None, **extra):
        """Route log line (unless log=False) and the same as a telemetry/event of kind `kind` (default `event`)."""
        rec = {'place': place, 'pose': rounded_pose(self._pose()), 'odom': rounded_pose(self._pose('odom')),
               'fit': self._fit, **extra}
        if log:
            self._log({'t': round(self.get_clock().now().nanoseconds * 1e-9, 3), 'event': event, **rec})
        self._tevent(kind or event, **rec)

    def _fail(self, goal_handle, message, refused=False):
        self.get_logger().warn(f'escort to {goal_handle.request.destination} failed: {message}')
        if refused:
            self._event('refused', goal_handle.request.destination, log=False, message=message)
        goal_handle.abort()
        return Escort.Result(success=False, message=message)

    def _execute(self, goal_handle):
        place = goal_handle.request.destination
        goal = goal_for(self._map, place)
        if goal is None:
            return self._fail(goal_handle, f'no pose for {place!r}', refused=True)
        if self._halted:
            return self._fail(goal_handle, 'localisation lost: not escorting', refused=True)
        if not self._nav.wait_for_server(timeout_sec=float(self.get_parameter('nav2_wait_s').value)):
            return self._fail(goal_handle, 'navigate_to_pose not available', refused=True)

        self._clear_old_marks()
        candidates = goal_candidates(self._map, place)
        if len(candidates) > 1:
            goal = self._nearest_reachable(place, candidates, goal_handle)
            if goal is None:
                return self._fail(goal_handle, 'no reachable goal for this semantic destination', refused=True)
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = PoseStamped()
        nav_goal.pose.header.frame_id = self.get_parameter('map_frame').value  # stamp 0 = latest transform
        nav_goal.pose.pose.position.x, nav_goal.pose.pose.position.y = goal.x, goal.y
        nav_goal.pose.pose.orientation.z, nav_goal.pose.pose.orientation.w = goal.qz, goal.qw

        def feedback(msg):
            fb = Escort.Feedback()
            fb.distance_remaining_m = float(msg.feedback.distance_remaining)
            goal_handle.publish_feedback(fb)

        self.get_logger().info(f'escorting to {place} at ({goal.x:.2f}, {goal.y:.2f})')
        first = True
        while True:
            sent = self._nav.send_goal_async(nav_goal, feedback_callback=feedback)
            while not sent.done():
                time.sleep(0.05)
            nav_handle = sent.result()
            if nav_handle is None or not nav_handle.accepted:
                if not first:
                    self._place = None
                    self._event('end', place, status=-1, message='Nav2 rejected the goal after a wait')
                return self._fail(goal_handle, 'Nav2 rejected the goal', refused=first)
            if first:
                self._place = place
                self._event('start', place, goal=[round(goal.x, 2), round(goal.y, 2)])
                first = False
            result = nav_handle.get_result_async()
            cancel_sent = halted = paused = False
            while not result.done():
                if (goal_handle.is_cancel_requested or self._halted) and not cancel_sent:
                    halted = self._halted and not goal_handle.is_cancel_requested
                    nav_handle.cancel_goal_async()
                    cancel_sent = True
                    self._event('cancel', place, log=False, reason='localisation_lost' if halted else 'visitor')
                elif self._yield and not cancel_sent:
                    nav_handle.cancel_goal_async()
                    cancel_sent = paused = True
                    self._event('cancel', place, log=False, reason='people')
                time.sleep(0.05)
            status = result.result().status
            if not paused or status == GoalStatus.STATUS_SUCCEEDED:
                cancel_sent = cancel_sent and not paused   # arrived just as a wait began: still an arrival
                break   # arrived, failed, or cancelled by the visitor / localisation
            # Waiting for people: Nav2 is idle, the escort goes on.
            self.get_logger().info('waiting for people to pass')
            self._event('wait', place)
            started = time.monotonic()
            limit = float(self.get_parameter('max_people_wait_s').value)
            while (self._yield and not goal_handle.is_cancel_requested and not self._halted
                   and time.monotonic() - started < limit):
                time.sleep(0.05)
            if goal_handle.is_cancel_requested or self._halted:
                halted = self._halted and not goal_handle.is_cancel_requested
                status = GoalStatus.STATUS_CANCELED
                self._event('cancel', place, log=False, reason='localisation_lost' if halted else 'visitor',
                            during='wait')
                break
            self.get_logger().info(f'going on after {time.monotonic() - started:.1f} s')
            self._event('resume', place, kind='resend', waited_s=round(time.monotonic() - started, 1),
                        why='wait_limit' if self._yield else 'clear')

        pose = self._pose()
        distance = math.hypot(pose[0] - goal.x, pose[1] - goal.y) if pose else None
        success, message = outcome(status, distance, float(self.get_parameter('arrive_max_m').value))
        self._place = None
        self._event('end', place, status=int(status), message='localisation lost' if halted else message)
        if halted:
            return self._fail(goal_handle, 'localisation lost: escort cancelled')
        (self.get_logger().info if success or status != GoalStatus.STATUS_SUCCEEDED else self.get_logger().error)(
            f'escort to {place}: {message}')
        if success and not cancel_sent and (self._map.resolve(place) or place) in self.get_parameter('face_places').value:
            self._face(goal, goal_handle)
        if status == GoalStatus.STATUS_CANCELED or (cancel_sent and not success):
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return Escort.Result(success=success, message=message)

    def _nearest_reachable(self, place, candidates, escort_handle):
        """Use Nav2 paths from the current TF pose; never substitute straight-line distance."""
        if not self._planner.wait_for_server(timeout_sec=5.0):
            return None
        costs = {}
        for name, goal in candidates:
            costs[name] = None
            if escort_handle.is_cancel_requested or self._halted:
                return None
            request = ComputePathToPose.Goal()
            request.goal.header.frame_id = self.get_parameter('map_frame').value
            request.goal.pose.position.x, request.goal.pose.position.y = goal.x, goal.y
            request.goal.pose.orientation.z, request.goal.pose.orientation.w = goal.qz, goal.qw
            sent = self._planner.send_goal_async(request)
            deadline = time.monotonic()+10.0
            while not sent.done() and time.monotonic()<deadline:
                time.sleep(.02)
            if not sent.done() or sent.result() is None or not sent.result().accepted:
                continue
            handle = sent.result();result = handle.get_result_async()
            while not result.done() and time.monotonic()<deadline:
                time.sleep(.02)
            if not result.done():
                handle.cancel_goal_async()
                continue
            response = result.result()
            points = response.result.path.poses
            if response.status != GoalStatus.STATUS_SUCCEEDED or not points:
                continue
            end = points[-1].pose.position
            # NavFn may return a point within its tolerance around a blocked goal.
            if math.hypot(end.x-goal.x, end.y-goal.y)>.45:
                continue
            costs[name] = sum(math.hypot(b.pose.position.x-a.pose.position.x,
                                         b.pose.position.y-a.pose.position.y)
                              for a,b in zip(points,points[1:]))
        selected = shortest_reachable(costs)
        self._event('selected',place,candidate=selected,path_lengths_m=costs)
        return dict(candidates).get(selected)

    def _clear_old_marks(self):
        keep = float(self.get_parameter('clear_keep_m').value)
        if keep < 0:
            return
        if not self._clear.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('clear_except_global_costmap not available: escorting with the old obstacle marks')
            return
        # reset_distance is the side of the square kept (Nav2 clears outside x +- reset_distance / 2)
        done = self._clear.call_async(ClearCostmapExceptRegion.Request(reset_distance=2 * keep))
        deadline = time.monotonic() + 2.0
        while not done.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not done.done():
            self.get_logger().warn('clearing the global costmap timed out: escorting with the old obstacle marks')
        else:
            self.get_logger().info(f'global costmap: obstacle marks cleared beyond {keep:.2f} m of the robot')

    def _face(self, goal, goal_handle):
        """Turn in place to the goal's yaw (best effort: any problem is logged and the escort still counts as arrived)."""
        try:
            t = self._tf.lookup_transform(self.get_parameter('map_frame').value, 'base_footprint', rclpy.time.Time(),
                                          timeout=Duration(seconds=1.0)).transform.rotation
            err = heading_error(goal, math.atan2(2 * (t.w * t.z + t.x * t.y), 1 - 2 * (t.y * t.y + t.z * t.z)))
            if abs(err) <= float(self.get_parameter('face_tolerance_rad').value):
                return
            if not self._spin.wait_for_server(timeout_sec=1.0):
                self.get_logger().warn('spin not available: not turning to face the place')
                return
            self.get_logger().info(f'turning {math.degrees(err):.0f} deg to face the place')
            spin = Spin.Goal()
            spin.target_yaw, spin.time_allowance = float(err), Duration(seconds=25.0).to_msg()
            sent = self._spin.send_goal_async(spin)
            while not sent.done():
                time.sleep(0.05)
            handle = sent.result()
            if handle is None or not handle.accepted:
                self.get_logger().warn('Nav2 rejected the spin')
                return
            result = handle.get_result_async()
            cancelled = False
            while not result.done():
                if goal_handle.is_cancel_requested and not cancelled:
                    handle.cancel_goal_async()
                    cancelled = True
                time.sleep(0.05)
            self.get_logger().info(f'turn to face the place: status {result.result().status}')
        except Exception as e:  # noqa: BLE001 - the escort itself worked
            self.get_logger().warn(f'turn to face the place failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = Nav2Escort()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
