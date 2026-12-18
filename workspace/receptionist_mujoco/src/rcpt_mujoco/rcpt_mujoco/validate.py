"""Drive the installed receptionist over ROS and check the resulting MuJoCo trajectory."""

import argparse
import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, UInt64
from std_srvs.srv import SetBool
import yaml

from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.action import Escort
from rcpt_msgs.msg import Say

from .sites import SITES, load_site


class Validation(Node):
    def __init__(self, walking, site='validation', *, node_name='mujoco_validation'):
        super().__init__(node_name)
        self.walking = walking
        preset = load_site(site)
        floor = load_floor_map(preset.places)
        self.floor = floor
        self.site = site
        self.start = floor.poses[floor.start][:2]
        self.destination = floor.poses[preset.destination][:2]
        self.request = 'take me to ' + floor.names[preset.destination]['en']
        if preset.obstacle_xy:
            self.obstacle_xy = preset.obstacle_xy
        else:
            config = yaml.safe_load(preset.parameters.read_text())
            self.obstacle_xy = tuple(config['mujoco_sim']['ros__parameters']['obstacle_xy'])
        self.has_keepout = preset.nav_map is not None and site != 'hall_mu'
        self.mask = None
        self.keepout_entries = 0
        self.odom = None
        self.scan_range = None
        self.contact_steps = None
        self.min_obstacle_distance = math.inf
        self.max_lateral_deviation = 0.0
        self.status = {}
        self.replies = []
        self.typed = self.create_publisher(String, '/asr/typed', 10)
        self.escort = ActionClient(self, Escort, '/robot/escort')
        self.obstacle = self.create_client(SetBool, '/simulation/obstacle')
        self.create_subscription(Odometry, '/simulation/true_odom', self._on_pose, 10)  # the true pose (map frame)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(UInt64, '/simulation/contact_steps', self._on_contact_steps, 10)
        self.create_subscription(Say, '/dialogue/say', self._on_reply, 10)
        self.create_subscription(GoalStatusArray, '/robot/escort/_action/status', self._on_status,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if self.has_keepout:
            self.create_subscription(OccupancyGrid, '/filter_mask', self._on_mask,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    @property
    def xy(self):
        position = self.odom.pose.pose.position
        return position.x, position.y

    @property
    def stamp(self):
        stamp = self.odom.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9

    @property
    def stationary(self):
        twist = self.odom.twist.twist
        return math.hypot(twist.linear.x, twist.linear.y) < 0.01 and abs(twist.angular.z) < 0.02

    def _on_pose(self, msg):
        self.odom = msg
        self.min_obstacle_distance = min(self.min_obstacle_distance, math.dist(self.xy, self.obstacle_xy))
        self.max_lateral_deviation = max(self.max_lateral_deviation, abs(self.xy[1] - self.start[1]))
        if self.mask is not None:
            info = self.mask.info
            # The surveyed main-floor mask has zero yaw and is in the map frame, as the true pose.
            x = math.floor((self.xy[0] - info.origin.position.x) / info.resolution)
            y = math.floor((self.xy[1] - info.origin.position.y) / info.resolution)
            if 0 <= x < info.width and 0 <= y < info.height and self.mask.data[y * info.width + x] == 100:
                self.keepout_entries += 1

    def _on_mask(self, msg):
        self.mask = msg

    def _keepout_ready(self):
        subscribers = self.get_subscriptions_info_by_topic('/filter_mask')
        return self.mask is not None and {'local_costmap', 'global_costmap'} <= {s.node_name for s in subscribers}

    def _on_scan(self, msg):
        front = round(-msg.angle_min / msg.angle_increment)
        self.scan_range = min(msg.ranges[front - 10:front + 11])

    def _on_contact_steps(self, msg):
        self.contact_steps = msg.data

    def _on_reply(self, msg):
        self.replies.append(msg.text)
        print(f'Receptionist: {msg.text}', flush=True)

    def _on_status(self, msg):
        self.status.update((bytes(s.goal_info.goal_id.uuid), s.status) for s in msg.status_list)

    def wait(self, condition, description, timeout=30.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise RuntimeError(f'timed out waiting for {description}')
            rclpy.spin_once(self, timeout_sec=0.1)

    def _wait_active(self, name):
        client = self.create_client(GetState, f'/{name}/get_state')
        self.wait(client.service_is_ready, f'{name} lifecycle service', timeout=90.0)
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline:
            future = client.call_async(GetState.Request())
            try:
                self.wait(future.done, f'{name} lifecycle response', timeout=5.0)
            except RuntimeError:
                if not rclpy.ok() or time.monotonic() >= deadline:
                    raise
                time.sleep(0.2)
                continue
            if future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
            time.sleep(0.1)
        raise RuntimeError(f'{name} did not activate')

    def speak(self, text):
        print(f'Visitor: {text}', flush=True)
        self.typed.publish(String(data=text))

    def _wait_text_pipeline(self):
        # Matching the typed subscriber alone does not guarantee that every downstream link is ready.
        next_probe = 0.0

        def ready():
            nonlocal next_probe
            if any(reply.startswith('Hi,') for reply in self.replies):
                return True
            now = time.monotonic()
            if now >= next_probe:
                self.typed.publish(String(data='hello'))
                next_probe = now + 1.0
            return False

        self.wait(ready, 'a greeting through the receptionist pipeline', timeout=15.0)

    def _assert_stationary(self):
        if self.walking:
            # The policy needs time to decelerate from cruising speed and shift weight when commanded to stand.
            # Wait at least 1.0 s simulated and up to 3.0 s simulated until planar speed drops below 0.10 m/s,
            # using a generous wall-clock timeout so low-RTF runs do not fail while waiting on simulated time.
            min_settled = self.stamp + 1.0
            max_settled = self.stamp + 3.0

            def settled():
                if self.stamp < min_settled:
                    return False
                if self.stamp >= max_settled:
                    return True
                twist = self.odom.twist.twist
                return math.hypot(twist.linear.x, twist.linear.y) < 0.10 and abs(twist.angular.z) < 0.15

            self.wait(settled, 'the walking policy to settle', timeout=60.0)
        else:
            self.wait(lambda: self.stationary, 'the robot to come to rest', timeout=30.0)
        stop_xy = self.xy
        elapsed = self.stamp + 0.8
        tolerance = 0.15 if self.walking else 0.02

        def held():
            if math.dist(stop_xy, self.xy) > tolerance or (not self.walking and not self.stationary):
                raise RuntimeError('the robot moved during the stationary interval')
            return self.stamp >= elapsed

        self.wait(held, '0.8 simulated seconds at rest', timeout=60.0)

    def _wait_simulator(self, require_nav2=True, require_safety=True, *, timeout=30.0):
        self.wait(lambda: self.odom is not None and self.scan_range is not None and self.contact_steps is not None
                  and self.typed.get_subscription_count() and self.escort.server_is_ready(),
                  'the simulator and pipeline', timeout=timeout)
        if require_nav2:
            required = ('map_server', 'collision_monitor', 'bt_navigator')
        elif require_safety:
            required = ('map_server', 'collision_monitor')
        else:
            required = ()
        for name in required:
            self._wait_active(name)
        if require_nav2 and self.has_keepout:
            self.wait(self._keepout_ready, 'the keep-out mask on both Nav2 costmaps')

    def run(self, scenario):
        self._wait_simulator()
        self._wait_text_pipeline()
        spawn_tolerance = 0.30 if self.walking else 0.05
        if math.dist(self.xy, self.start) > spawn_tolerance or self.status:
            raise RuntimeError(f'start a fresh launch with site:={self.site} before each scenario')

        if scenario == 'obstacle':
            clear_range = self.scan_range
            self.wait(self.obstacle.service_is_ready, 'the obstacle service')
            future = self.obstacle.call_async(SetBool.Request(data=True))
            self.wait(future.done, 'the obstacle to be inserted')
            if not future.result().success:
                raise RuntimeError(future.result().message)
            self.wait(lambda: self.scan_range < clear_range - 1.0 and self.scan_range < 3.0,
                      'a new laser return from the corridor obstacle', timeout=5.0)

        self.speak(self.request)
        if scenario == 'escort':
            self.wait(lambda: math.dist(self.xy, self.start) >= 0.4 and self.status, 'the first escort to move')
            started = set(self.status)
            self.speak('stop')
            self.wait(lambda: any(self.status.get(goal) == GoalStatus.STATUS_CANCELED for goal in started),
                      'the original escort to cancel', timeout=8.0)
            self._assert_stationary()
            self.speak('continue')
        else:
            started = set()

        def arrived():
            new_statuses = {status for goal, status in self.status.items() if goal not in started}
            if GoalStatus.STATUS_ABORTED in new_statuses:
                raise RuntimeError('the escort action aborted')
            return (GoalStatus.STATUS_SUCCEEDED in new_statuses
                    and any(reply.startswith('We have arrived') for reply in self.replies))

        self.wait(arrived, 'a successful escort and arrival reply', timeout=75.0)
        self._assert_stationary()
        error = math.dist(self.xy, self.destination)
        if error > 0.5 or self.contact_steps != 0:
            raise RuntimeError(f'arrival error {error:.3f} m, contact steps {self.contact_steps}')
        if self.has_keepout:
            if self.keepout_entries:
                raise RuntimeError(f'{self.keepout_entries} pose samples inside keep-out zones')
            print('Keep-out mask active on both costmaps. No pose samples inside keep-out zones.', flush=True)
        if scenario == 'obstacle':
            if self.max_lateral_deviation < 0.6:
                raise RuntimeError('the trajectory did not go around the obstacle')
            print(f'Closest approach to obstacle center: {self.min_obstacle_distance:.3f} m', flush=True)
        print(f'PASS {scenario}: arrival error {error:.3f} m, no environment contact', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=('escort', 'obstacle'))
    parser.add_argument('--site', choices=SITES, default='validation')
    parser.add_argument('--walking', action='store_true', help='allow for the simulated G1’s settling time and sway')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Validation(args.walking, args.site)
    try:
        node.run(args.scenario)
    except RuntimeError as exc:
        parser.exit(1, f'FAIL {args.scenario}: {exc}\n')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
