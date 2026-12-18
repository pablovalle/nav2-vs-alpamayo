import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.msg import Intent

from .validator import validate


class SafetyNode(Node):
    def __init__(self):
        super().__init__('safety')
        self.declare_parameter('map_file', '')
        self.declare_parameter('escort_places', Parameter.Type.STRING_ARRAY)
        self._map = load_floor_map(self.get_parameter('map_file').value)
        self._escort_places = list(self.get_parameter('escort_places').value or [])
        self._pub = self.create_publisher(Intent, 'safety/intent', 10)
        self.create_subscription(Intent, 'nlu/intent_raw', self._on_intent, 10)
        self.get_logger().info(f'safety ready, escort allowed to: {self._escort_places or "all places"}')

    def _on_intent(self, msg: Intent):
        v = validate(msg.action, msg.destination, self._map, self._escort_places, item=msg.item, said=msg.raw_text)
        out = Intent()
        out.header, out.query, out.language, out.raw_text = msg.header, msg.query, msg.language, msg.raw_text
        out.action, out.destination, out.item = v.action, v.destination, v.item
        out.reason = v.reason or msg.reason
        out.proc_time_s, out.source = msg.proc_time_s, msg.source
        if v.reason:
            self.get_logger().warn(f'intent changed: {v.reason} (said: {msg.raw_text!r})')
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
