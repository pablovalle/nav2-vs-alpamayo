"""Exit successfully only when measured odometry and AMCL TF are usable.

This sequences Nav2 lifecycle startup after IMU initialization. It never
publishes poses, commands or TF and never subscribes to simulator truth.
"""
from collections import deque
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,PointCloud2
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener


class Ready(Node):
    def __init__(self):
        super().__init__('localization_ready')
        # Keep a time span, not just three samples: a 50/100/150 Hz source
        # cannot span the 150 ms warmup in a three-element deque.
        self.samples=deque(maxlen=64)
        self.last_imu=None;self.last_cloud=None
        self.expected_odom=self.declare_parameter('expected_odom_node','lio_odom').value
        self.create_subscription(PointCloud2,'/sensors/lidar/points',self.cloud,qos_profile_sensor_data)
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.create_subscription(Odometry,'/odom',self.odom,10)
        # Loading the renderer is not estimator initialization. In particular,
        # Isaac can spend over 75 wall seconds compiling before any sensor exists.
        # Keep a bounded bootstrap watchdog, then the original measured-readiness
        # budget, starting at the first IMU sample. No truth pose is consulted.
        self.started_wall=time.monotonic();self.sensor_started_wall=None
        self.bootstrap_timeout_s=float(self.declare_parameter('bootstrap_timeout_s',300.).value)
        self.localization_timeout_s=float(self.declare_parameter('localization_timeout_s',75.).value)
        if not all(math.isfinite(v) and v>0 for v in (self.bootstrap_timeout_s,self.localization_timeout_s)):
            raise ValueError('Readiness timeouts must be finite and positive')
        self.create_subscription(Imu,'/sensors/imu',self.sensor_seen,qos_profile_sensor_data)

    def cloud(self,msg):
        self.last_cloud=Time.from_msg(msg.header.stamp).nanoseconds

    def sensor_seen(self,_msg):
        if _msg is not None:self.last_imu=Time.from_msg(_msg.header.stamp).nanoseconds
        if self.sensor_started_wall is None:
            self.sensor_started_wall=time.monotonic()
            self.get_logger().info('First IMU received; starting measured localization readiness budget.')

    def deadline(self):
        if self.sensor_started_wall is None:return self.started_wall+self.bootstrap_timeout_s
        return self.sensor_started_wall+self.localization_timeout_s

    def odom(self,msg):
        if msg.header.frame_id!='odom' or msg.child_frame_id!='base_footprint':return
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        values=(p.x,p.y,p.z,q.x,q.y,q.z,q.w,
                msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.linear.z,
                msg.twist.twist.angular.x,msg.twist.twist.angular.y,msg.twist.twist.angular.z)
        if not all(math.isfinite(v) for v in values):return
        if abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1.)>.02:return
        stamp=Time.from_msg(msg.header.stamp)
        if not self.samples or stamp.nanoseconds>self.samples[-1].nanoseconds:self.samples.append(stamp)

    def ready(self):
        if len(self.samples)<3 or self.last_imu is None or self.last_cloud is None:return False
        now=self.get_clock().now().nanoseconds
        if any(not -0.15<=(now-stamp)/1e9<=.5 for stamp in (self.last_imu,self.last_cloud)):return False
        owners=[entry.node_name for entry in self.get_publishers_info_by_topic('/odom')]
        if owners!=[self.expected_odom]:return False
        latest=self.samples[-1];age=(self.get_clock().now().nanoseconds-latest.nanoseconds)/1e9
        # Odometry and its TF travel on separate DDS topics. The newest odom
        # callback can precede its TF by one executor turn. Require a jointly
        # available *measured* sample within the same 0.5 s watchdog, rather than
        # interpreting that transport ordering as localization loss.
        return (-0.15<=age<=.5 and self.samples[-1].nanoseconds-self.samples[0].nanoseconds>=150000000 and
                any(-0.15<=(now-stamp.nanoseconds)/1e9<=.5 and
                    self.buffer.can_transform('map','base_footprint',stamp) for stamp in reversed(self.samples)))


from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.executors import ExternalShutdownException

def main():
    rclpy.init();node=Ready();code=1
    try:
        while rclpy.ok() and time.monotonic()<node.deadline():
            rclpy.spin_once(node,timeout_sec=.05)
            if node.ready():
                node.get_logger().info('Fresh sensors, unique measured odometry and global TF ready; Nav2 may start.');code=0;break
        if code:
            phase='sensor bootstrap' if node.sensor_started_wall is None else 'measured localization'
            node.get_logger().error(f'Timed out waiting for {phase}; navigation remains disabled.')
    except _rclpy.RCLError as exc:
        # Humble can invalidate a wait set while SIGINT shuts down the context.
        if rclpy.ok() or 'context is not valid' not in str(exc):
            raise
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()
    return code


def require_measured_localization(node,timeout_s=30.):
    """Check functional measured state and released halt just before dispatching a task."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger
    halted=[None]
    halt_sub=node.create_subscription(
        Bool,'/localization/halt',lambda msg:halted.__setitem__(0,bool(msg.data)),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE),
    )
    client=node.create_client(Trigger,'/localization/check_ready')
    end=time.monotonic()+timeout_s;future=None;last='supervisor service unavailable'
    try:
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
            if future is None and client.service_is_ready():future=client.call_async(Trigger.Request())
            if future is not None and future.done():
                result=future.result()
                if result and result.success and halted[0] is False:return result.message
                if result and result.success and halted[0] is not False:
                    last='waiting for /localization/halt release'
                else:
                    last=result.message if result else 'no readiness response'
                future=None
        raise RuntimeError('STARTUP_LOCALIZATION_NOT_READY: '+last)
    finally:
        node.destroy_client(client)
        node.destroy_subscription(halt_sub)
