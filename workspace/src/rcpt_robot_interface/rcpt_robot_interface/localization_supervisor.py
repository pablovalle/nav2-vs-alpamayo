"""Measured-state readiness and loss supervision, without any truth subscription.

Uses the existing driver's halt interface. A stale input is never re-stamped or
replaced by simulator state. Recovery means fresh measured state and scan-map
fit again; map-only recovery is delegated to the physical localization_watch.
"""
import json
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import Bool,Float32,String
from std_srvs.srv import Trigger
from .localization_ready import Ready


class Supervisor(Ready):
    def __init__(self):
        super().__init__()
        self.fit_halt=False;self.fit=None;self.fit_stamp=None;self.previous=None
        self.halt_pub=self.create_publisher(Bool,'/localization/halt',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.health_pub=self.create_publisher(String,'/localization/health',10)
        self.create_subscription(Bool,'/localization/fit_halt',lambda msg:setattr(self,'fit_halt',msg.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float32,'/localization/fit',self.on_fit,10)
        self.create_service(Trigger,'/localization/check_ready',self.check)
        self.create_timer(.1,self.tick)
        self.halt_pub.publish(Bool(data=True))

    def on_fit(self,msg):
        self.fit=msg.data;self.fit_stamp=self.get_clock().now().nanoseconds

    def health(self):
        now=self.get_clock().now().nanoseconds
        measured=self.ready()
        fit_fresh=self.fit_stamp is not None and -0.15<=(now-self.fit_stamp)/1e9<=2.5 and math.isfinite(self.fit)
        good=measured and fit_fresh and not self.fit_halt
        return dict(ready=bool(good),sim_time_s=now/1e9,measured_state_ready=bool(measured),
            fit=self.fit,fit_recent=bool(fit_fresh),fit_halt=bool(self.fit_halt),
            imu_age_s=(now-self.last_imu)/1e9 if self.last_imu is not None else None,
            cloud_age_s=(now-self.last_cloud)/1e9 if self.last_cloud is not None else None,
            odom_age_s=(now-self.samples[-1].nanoseconds)/1e9 if self.samples else None,
            truth_used=False)

    def _publish_state(self, state):
        good = state['ready']
        if good != self.previous:
            self.get_logger().info(
                ('Measured localization ready: ' if good else 'Holding motion; measured localization unavailable: ')
                + json.dumps(state)
            )
            self.previous = good
        self.halt_pub.publish(Bool(data=not good))
        self.health_pub.publish(String(data=json.dumps(state)))

    def check(self, request, response):
        state = self.health()
        self._publish_state(state)
        response.success = state['ready']
        response.message = json.dumps(state)
        return response

    def tick(self):
        self._publish_state(self.health())


from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.executors import ExternalShutdownException

def main():
    rclpy.init();node=Supervisor()
    try:rclpy.spin(node)
    except _rclpy.RCLError as exc:
        # Humble can invalidate a wait set while SIGINT shuts down the context.
        if rclpy.ok() or 'context is not valid' not in str(exc):
            raise
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()
