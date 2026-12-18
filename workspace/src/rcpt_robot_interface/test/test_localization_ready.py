"""Safety readiness follows a fresh jointly available odometry/TF sample."""
from collections import deque
from types import SimpleNamespace
from rclpy.time import Time
from rcpt_robot_interface.localization_ready import Ready

def state(now=1.1,owners=('lio_odom',),tf_stamps=(.9,)):
    ns=lambda value:round(value*1e9)
    return SimpleNamespace(samples=deque(Time(nanoseconds=ns(t)) for t in (.8,.9,1.)),
        last_imu=ns(1.05),last_cloud=ns(1.),expected_odom='lio_odom',
        get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=ns(now))),
        get_publishers_info_by_topic=lambda _: [SimpleNamespace(node_name=n) for n in owners],
        buffer=SimpleNamespace(can_transform=lambda a,b,t:t.nanoseconds in [ns(v) for v in tf_stamps]))

def test_separate_dds_delivery_order_does_not_halt_on_fresh_joint_state():
    assert Ready.ready(state())  # newest odometry's TF has not arrived yet

def test_no_stale_pose_or_duplicate_publisher_can_pass():
    assert not Ready.ready(state(now=2.))
    assert not Ready.ready(state(owners=('lio_odom','second_odom')))
    assert not Ready.ready(state(tf_stamps=()))

def test_high_rate_source_spans_warmup_and_invalid_odometry_is_not_freshened():
    import rclpy
    from nav_msgs.msg import Odometry
    rclpy.init(args=[]);node=Ready()
    try:
        msg=Odometry();msg.header.frame_id='odom';msg.child_frame_id='base_footprint';msg.pose.pose.orientation.w=1.
        for i in range(31):
            msg.header.stamp=Time(nanoseconds=i*10000000).to_msg();node.odom(msg)
        assert len(node.samples)>=16
        assert node.samples[-1].nanoseconds-node.samples[0].nanoseconds>=150000000
        previous=list(node.samples)
        msg.header.stamp=Time(nanoseconds=400000000).to_msg();msg.pose.pose.position.x=float('nan');node.odom(msg)
        assert list(node.samples)==previous
        msg.pose.pose.position.x=0.;msg.pose.pose.orientation.w=0.;node.odom(msg)
        assert list(node.samples)==previous
    finally:node.destroy_node();rclpy.try_shutdown()


def test_supervisor_check_releases_halt_synchronously():
    from rcpt_robot_interface.localization_supervisor import Supervisor
    published_halt=[];published_health=[]
    sup=SimpleNamespace(
        previous=False,
        health=lambda:{'ready':True,'sim_time_s':1.0},
        get_logger=lambda:SimpleNamespace(info=lambda _:None),
        halt_pub=SimpleNamespace(publish=lambda msg:published_halt.append(msg.data)),
        health_pub=SimpleNamespace(publish=lambda msg:published_health.append(msg.data)),
    )
    sup._publish_state=lambda state:Supervisor._publish_state(sup,state)
    resp=SimpleNamespace(success=False,message='')
    out=Supervisor.check(sup,None,resp)
    assert out.success is True
    assert published_halt==[False]
    assert sup.previous is True
    assert len(published_health)==1
