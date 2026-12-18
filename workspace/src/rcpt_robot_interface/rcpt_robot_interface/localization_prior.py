"""Publish an uncertain operator prior once AMCL and measured odometry are ready.

No simulator, truth or command subscriptions. This node is also usable with a
physical robot; x/y/yaw are map/operator configuration, not measured truth.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer,TransformListener


class Prior(Node):
    def __init__(self):
        super().__init__('localization_prior')
        self.pose=self.declare_parameter('pose',[0.,0.,0.]).value
        self.xy_std=float(self.declare_parameter('position_std_m',.2).value)
        self.yaw_std=math.radians(float(self.declare_parameter('yaw_std_deg',10.).value))
        if len(self.pose)!=3 or not all(math.isfinite(v) for v in self.pose):raise ValueError('Invalid operator prior')
        if not all(math.isfinite(v) and v>0 for v in (self.xy_std,self.yaw_std)):
            raise ValueError('Prior uncertainty must be finite and positive')
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.publisher=self.create_publisher(PoseWithCovarianceStamped,'/initialpose',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.client=self.create_client(GetState,'/amcl/get_state');self.query=None;self.sent=False
        self.create_timer(.1,self.tick)

    def tick(self):
        if self.sent or not self.client.service_is_ready():return
        if self.query is None:self.query=self.client.call_async(GetState.Request());return
        if not self.query.done():return
        active=self.query.result() is not None and self.query.result().current_state.label=='active';self.query=None
        if not active or not self.buffer.can_transform('odom','base_footprint',Time()):return
        msg=PoseWithCovarianceStamped();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
        msg.pose.pose.position.x,msg.pose.pose.position.y=map(float,self.pose[:2])
        msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=math.sin(self.pose[2]/2),math.cos(self.pose[2]/2)
        msg.pose.covariance[0]=msg.pose.covariance[7]=self.xy_std**2;msg.pose.covariance[35]=self.yaw_std**2
        self.publisher.publish(msg);self.sent=True
        self.get_logger().info('Operator prior published with explicit uncertainty; no automatic truth reset.')


from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.executors import ExternalShutdownException

def main():
    rclpy.init();node=Prior()
    try:rclpy.spin(node)
    except _rclpy.RCLError as exc:
        # Humble can invalidate a wait set while SIGINT shuts down the context.
        if rclpy.ok() or 'context is not valid' not in str(exc):
            raise
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()
