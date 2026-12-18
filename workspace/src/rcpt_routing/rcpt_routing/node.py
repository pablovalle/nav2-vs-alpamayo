import rclpy
from rclpy.node import Node

from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.srv import PlanRoute

from .planner import plan_route


class RoutingNode(Node):
    def __init__(self):
        super().__init__('routing')
        self.declare_parameter('map_file', '')
        self._map = load_floor_map(self.get_parameter('map_file').value)
        self.create_service(PlanRoute, 'routing/plan', self._on_plan)
        self.get_logger().info(f'routing ready, {len(self._map.places)} places')

    def _on_plan(self, req, res):
        plan = plan_route(self._map, req.origin, req.destination)
        res.success, res.waypoints, res.directions = plan.success, plan.waypoints, plan.directions
        res.distance_m, res.error = float(plan.distance_m), plan.error
        return res


def main(args=None):
    rclpy.init(args=args)
    node = RoutingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
