"""Evaluation-only logger: compare TF navigation pose to independent truth.

Never publishes pose, TF, commands, goals or localization corrections. Missing
transforms are retained as missing samples rather than silently removed.
"""
from collections import deque
import csv
import json
import numpy as np
import math
import signal
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan,Imu
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Metrics(Node):
    def __init__(self):
        super().__init__('localization_metrics')
        path=Path(self.declare_parameter('output_file','localization.csv').value)
        path.parent.mkdir(parents=True,exist_ok=True)
        self.stream=path.open('x',newline='')
        self.writer=csv.writer(self.stream)
        self.writer.writerow(['sim_time_s','status','true_x_m','true_y_m','true_yaw_rad',
                              'estimate_x_m','estimate_y_m','estimate_yaw_rad','position_error_m','yaw_error_rad'])
        self.odom_stream=path.with_suffix('.odom.csv').open('x',newline='')
        self.odom_writer=csv.writer(self.odom_stream)
        self.odom_writer.writerow(['receipt_sim_s','header_s','x_m','y_m','yaw_rad','vx','vy','wz'])
        self.sensor_stream=path.with_suffix('.sensors.jsonl').open('x')
        self.amcl_stream=path.with_suffix('.amcl.jsonl').open('x')
        self.prior_stream=path.with_suffix('.prior.jsonl').open('x')
        self.imu_stream=path.with_suffix('.imu.jsonl').open('x')
        self.scan_path=path.with_suffix('.scans.npz');self.scans=[];self.scan_metadata=None
        self.audit_path=path.with_suffix('.parameters.json')
        self.expected=json.loads(self.declare_parameter('expected_amcl','{}').value)
        generic=json.loads(self.declare_parameter('expected_localizer','{}').value)
        if generic:self.expected=generic
        self.localizer_node=self.declare_parameter('localizer_node','amcl').value
        self.configuration=json.loads(self.declare_parameter('configuration_metadata','{}').value)
        self.audit_done=False;self.audit_query=None
        self.audit_client=self.create_client(GetParameters,'/'+self.localizer_node+'/get_parameters') if self.expected else None
        self.pending=deque();self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.create_subscription(Odometry,'/simulation/true_odom',self.pending.append,100)
        self.create_subscription(Odometry,'/odom',self.odom,100)
        self.create_subscription(String,'/simulation/sensor_stats',self.sensors,100)
        self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose' if self.localizer_node=='amcl' else '/pose',self.amcl_pose,100)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.prior_pose,10)
        self.create_subscription(LaserScan,'/localization/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(Imu,'/sensors/imu',self.imu,qos_profile_sensor_data)
        archive=self.declare_parameter('sensor_archive','').value
        self.archive=None
        if archive:
            from .sensor_archive import SensorArchive
            self.archive=SensorArchive(self,archive)
        self.create_timer(.05,self.tick)

    def odom(self,msg):
        p=msg.pose.pose.position;v=msg.twist.twist
        self.odom_writer.writerow([self.get_clock().now().nanoseconds/1e9,
            msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,p.x,p.y,yaw(msg.pose.pose.orientation),
            v.linear.x,v.linear.y,v.angular.z]);self.odom_stream.flush()

    def sensors(self,msg):
        self.sensor_stream.write(msg.data+'\n');self.sensor_stream.flush()

    def amcl_pose(self,msg):
        p=msg.pose.pose.position
        self.amcl_stream.write(json.dumps(dict(stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
            receipt_s=self.get_clock().now().nanoseconds/1e9,x=p.x,y=p.y,yaw=yaw(msg.pose.pose.orientation),
            covariance=list(msg.pose.covariance)))+'\n');self.amcl_stream.flush()

    def prior_pose(self,msg):
        p=msg.pose.pose.position
        self.prior_stream.write(json.dumps(dict(stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
            frame=msg.header.frame_id,x=p.x,y=p.y,yaw=yaw(msg.pose.pose.orientation),
            covariance=list(msg.pose.covariance)))+'\n');self.prior_stream.flush()

    def scan(self,msg):
        self.scan_metadata=dict(angle_min=msg.angle_min,angle_increment=msg.angle_increment,
            range_min=msg.range_min,range_max=msg.range_max,frame=msg.header.frame_id)
        self.scans.append((msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                           self.get_clock().now().nanoseconds,np.asarray(msg.ranges,dtype=np.float32)))

    def imu(self,msg):
        self.imu_stream.write(json.dumps(dict(stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
            receipt_s=self.get_clock().now().nanoseconds/1e9,frame=msg.header.frame_id,
            gyro_rad_s=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
            accel_mps2=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z]))+'\n')
        self.imu_stream.flush()

    def audit(self):
        if self.audit_done or not self.audit_client or not self.audit_client.service_is_ready():return
        if self.audit_query is None:
            request=GetParameters.Request();request.names=list(self.expected)
            self.audit_query=self.audit_client.call_async(request);return
        if not self.audit_query.done():return
        values=self.audit_query.result().values
        # ROS parameter services can appear before the localizer declares its
        # configuration. Do not mark an uninitialized service as a failed audit.
        if len(values)!=len(self.expected) or any(value.type==0 for value in values):
            self.audit_path.with_suffix('.pending.json').write_text(json.dumps(dict(
                node=self.localizer_node,missing=[name for name,value in zip(self.expected,values) if value.type==0])))
            self.audit_query=None
            return
        effective=dict(zip(self.expected,[parameter_value_to_python(value) for value in values]))
        mismatch={key:{'expected':value,'effective':effective.get(key)} for key,value in self.expected.items()
                  if effective.get(key)!=value}
        self.audit_path.write_text(json.dumps(dict(expected=self.expected,effective=effective,mismatches=mismatch,
            verified=not mismatch,metadata=self.configuration),indent=2)+'\n')
        self.audit_done=True
        if mismatch:self.get_logger().error('Global localizer parameter audit failed: '+str(mismatch))

    def tick(self,closing=False):
        if not closing:self.audit()
        now=self.get_clock().now().nanoseconds/1e9
        while self.pending:
            msg=self.pending[0];stamp=Time.from_msg(msg.header.stamp);t=stamp.nanoseconds/1e9
            p=msg.pose.pose.position;heading=yaw(msg.pose.pose.orientation)
            try:
                tf=self.buffer.lookup_transform('map','base_footprint',stamp).transform
            except TransformException:
                if not closing and now-t<1.:
                    break
                self.writer.writerow([t,'missing_transform',p.x,p.y,heading,*(['']*5)])
            else:
                h=yaw(tf.rotation)
                self.writer.writerow([t,'matched',p.x,p.y,heading,tf.translation.x,tf.translation.y,h,
                    math.hypot(p.x-tf.translation.x,p.y-tf.translation.y),math.remainder(h-heading,math.tau)])
            self.pending.popleft()
        self.stream.flush()

    def destroy_node(self):
        # A process-group SIGINT can be followed by launch's forwarded SIGINT.
        # Finish the trace once, without interrupting ZIP compression halfway.
        previous=signal.signal(signal.SIGINT,signal.SIG_IGN)
        try:
            self.close_recording()
        finally:
            signal.signal(signal.SIGINT,previous)
        return super().destroy_node()

    def close_recording(self):
        if self.archive:self.archive.close()
        self.tick(closing=True)
        self.stream.close()
        self.odom_stream.close();self.sensor_stream.close()
        self.amcl_stream.close()
        self.prior_stream.close()
        self.imu_stream.close()
        if self.scans:
            temporary=self.scan_path.with_suffix('.partial.npz')
            np.savez_compressed(temporary,stamp_ns=np.array([row[0] for row in self.scans],dtype=np.int64),
                receipt_ns=np.array([row[1] for row in self.scans],dtype=np.int64),
                ranges=np.stack([row[2] for row in self.scans]),metadata=json.dumps(self.scan_metadata))
            temporary.replace(self.scan_path)


from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.executors import ExternalShutdownException

def main():
    rclpy.init();node=Metrics()
    try:rclpy.spin(node)
    except (_rclpy.RCLError, RuntimeError) as exc:
        # Humble can invalidate a wait set or pybind handle while SIGINT shuts down the context.
        if rclpy.ok():
            raise
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()
