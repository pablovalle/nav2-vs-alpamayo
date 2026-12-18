"""Evaluation-only lossless ROS archive, independent of navigation state sources."""
import csv,time
from pathlib import Path
import rosbag2_py
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS={
 '/asr/transcript':'rcpt_msgs/msg/Transcript','/dialogue/say':'rcpt_msgs/msg/Say',
 '/clock':'rosgraph_msgs/msg/Clock','/tf':'tf2_msgs/msg/TFMessage','/tf_static':'tf2_msgs/msg/TFMessage',
 '/sensors/lidar/points':'sensor_msgs/msg/PointCloud2','/sensors/imu':'sensor_msgs/msg/Imu',
 '/scan':'sensor_msgs/msg/LaserScan','/localization/scan':'sensor_msgs/msg/LaserScan',
 '/odom':'nav_msgs/msg/Odometry','/rko_lio/odom':'nav_msgs/msg/Odometry',
 '/simulation/true_odom':'nav_msgs/msg/Odometry','/simulation/control_trace':'std_msgs/msg/String',
 '/cmd_vel_nav':'geometry_msgs/msg/Twist','/cmd_vel':'geometry_msgs/msg/Twist','/cmd_vel_safe':'geometry_msgs/msg/Twist',
 '/rko_lio/reset_count':'std_msgs/msg/UInt32','/robot/odom_reset':'std_msgs/msg/String',
 '/localization/status':'std_msgs/msg/String',
 '/localization/fit':'std_msgs/msg/Float32','/localization/halt':'std_msgs/msg/Bool',
 '/localization/fit_halt':'std_msgs/msg/Bool',
 '/localization/health':'std_msgs/msg/String','/pose':'geometry_msgs/msg/PoseWithCovarianceStamped',
 '/amcl_pose':'geometry_msgs/msg/PoseWithCovarianceStamped','/initialpose':'geometry_msgs/msg/PoseWithCovarianceStamped'}

class SensorArchive:
    def __init__(self,node,path):
        path=Path(path);self.node=node;self.closed=False;self.counts={};self.subscriptions=[]
        self.writer=rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='sqlite3'),
                         rosbag2_py.ConverterOptions('cdr','cdr'))
        self.index=path.with_suffix('.timing.csv').open('x',newline='');self.csv=csv.writer(self.index)
        self.csv.writerow(['sequence','topic','source_stamp_ns','receipt_sim_ns','receipt_monotonic_ns'])
        for topic,kind in TOPICS.items():
            self.writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=kind,serialization_format='cdr'))
            static=topic in ('/tf_static','/rko_lio/reset_count','/localization/halt','/localization/fit_halt');qos=QoSProfile(depth=1000,reliability=ReliabilityPolicy.RELIABLE if static else ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL if static else DurabilityPolicy.VOLATILE)
            self.subscriptions.append(node.create_subscription(get_message(kind),topic,lambda msg,topic=topic:self.record(topic,msg),qos))
    def record(self,topic,msg):
        if self.closed:return
        now=self.node.get_clock().now().nanoseconds;header=getattr(msg,'header',None)
        source=header.stamp.sec*10**9+header.stamp.nanosec if header else ''
        self.counts[topic]=self.counts.get(topic,0)+1
        self.writer.write(topic,serialize_message(msg),now)
        self.csv.writerow([sum(self.counts.values()),topic,source,now,time.monotonic_ns()])
    def close(self):
        if self.closed:return
        self.closed=True
        for sub in self.subscriptions:self.node.destroy_subscription(sub)
        self.subscriptions=[];self.index.flush();self.index.close()
        # Humble SequentialWriter closes and emits metadata on destruction.
        self.writer=None
