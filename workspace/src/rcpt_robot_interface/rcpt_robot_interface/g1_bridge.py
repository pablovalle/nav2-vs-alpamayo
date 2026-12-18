"""Drives the Unitree G1 from Nav2: subscribes to cmd_vel and calls the SDK's LocoClient (unitree_sdk2py, in the
image at /opt/unitree_sdk2_python) through G1Driver (limits + watchdogs, in g1_cmd.py). Also subscribes to the
odometry (`odom_topic`, lio_odom's /odom): no Move while it is stale, nor when a turn does not change its heading, nor while
`localization/halt` is True (localization_watch: the scan no longer fits the map).
The robot must already be standing in run mode, FSM 801 (g1_control: Damp -> StandUp, FSM 4 -> SetFsmId(801), with the
remote on; the SDK's Start() sends FSM 500, which this firmware ignores). The bridge never changes the FSM; it warns
at start if the robot is not in 801. Walked the robot on 2026-11-04: start in a cleared area, keep the remote's stop
at hand."""
import json
import math
import os
import subprocess
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from .g1_cmd import G1Driver, Limits


class WorkerLocoClient:
    """The LocoClient calls the bridge uses, run in g1_sdk_worker.py (a child process without ROS's libraries)."""

    def __init__(self, iface: str, timeout_s: float):
        env = dict(os.environ)
        env.pop('LD_LIBRARY_PATH', None)  # the system linker then finds the libddsc the SDK's cyclonedds was built on
        worker = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'g1_sdk_worker.py')
        self._proc = subprocess.Popen([sys.executable, worker, iface, str(timeout_s)], env=env, text=True,
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def _send(self, *req):
        self._proc.stdin.write(json.dumps(req) + '\n')
        self._proc.stdin.flush()

    def GetFsmId(self):
        self._send('fsm')
        return tuple(json.loads(self._proc.stdout.readline() or '[-1, null]'))

    def Move(self, vx, vy, vyaw, continous_move=False):
        self._send('move', vx, vy, vyaw)

    def StopMove(self):
        self._send('stop')

    def close(self):
        if self._proc.poll() is None:
            self._proc.stdin.close()  # the worker sends StopMove and exits
            try:
                self._proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()


def make_loco_client(iface: str, timeout_s: float, logger):
    """The SDK's LocoClient in this process, or in a worker process where the SDK cannot share it with rclpy.

    On arm64 (the G1's Orin) the SDK's cyclonedds is built against /opt/cyclonedds's libddsc 0.10.2 and rclpy has
    already loaded ROS's 0.10.5 under the same soname: ChannelFactoryInitialize fails (and would corrupt writes if it
    did not). On amd64 the SDK's wheel bundles its own libddsc and the in-process client works.
    """
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    try:
        ChannelFactoryInitialize(0, iface)
    except Exception:  # the SDK raises a bare Exception
        logger.info('unitree SDK cannot share this process with rclpy (two libddsc builds): using g1_sdk_worker.py')
        return WorkerLocoClient(iface, timeout_s)
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    client = LocoClient()
    client.SetTimeout(timeout_s)
    client.Init()
    return client


class G1Bridge(Node):
    def __init__(self):
        super().__init__('g1_bridge')
        self.declare_parameter('network_interface', 'enp2s0')   # PC NIC on the robot's network; robot at 192.168.123.161
        self.declare_parameter('walk_fsm_id', 801)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('rpc_timeout_s', 0.5)   # each SDK call blocks until the robot answers or this expires
        self.declare_parameter('odom_topic', '/odom')
        defaults = Limits()
        for name in vars(defaults):
            self.declare_parameter(name, getattr(defaults, name))
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        limits = Limits(**{n: float(p(n)) for n in vars(defaults)})

        self._client = client = make_loco_client(p('network_interface'), float(p('rpc_timeout_s')), self.get_logger())
        code, fsm_id = client.GetFsmId()
        if code != 0:
            self.get_logger().warn(f'GetFsmId on {p("network_interface")} -> code {code}: no answer from the robot '
                                   '(wrong interface, or the loco service is not up)')
        elif fsm_id != p('walk_fsm_id'):
            self.get_logger().warn(f'G1 is in FSM {fsm_id}, not {p("walk_fsm_id")} (run mode): Move() will do nothing '
                                   'until it is stood up and switched to run mode')
        else:
            self.get_logger().info(f'G1 loco client on {p("network_interface")}, FSM {fsm_id} (run mode)')

        self._driver = G1Driver(client, limits)
        self._block_reason = None
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(Odometry, p('odom_topic'), self._on_odom, 20)
        # localisation lost (localization_watch): hold the robot until it is back; latched, so a late start still sees it
        self.create_subscription(Bool, 'localization/halt', lambda m: self._driver.set_halt(bool(m.data)), QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(1.0 / float(p('rate_hz')), self._tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg: Twist):
        self._driver.on_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z, self._now())

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self._driver.on_odom(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), self._now())

    def _tick(self):
        sent = self._driver.tick(self._now())
        reason = self._driver.block_reason
        if reason != self._block_reason:
            if reason:
                self.get_logger().warn(f'holding cmd_vel: {reason}')
            self._block_reason = reason
        if sent == 'stop':
            self.get_logger().info(f'StopMove ({reason or "cmd_vel stopped or stale"})')

    def shutdown(self):
        self._driver.shutdown()
        if isinstance(self._client, WorkerLocoClient):
            self._client.close()


def main(args=None):
    rclpy.init(args=args)
    node = G1Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
