"""Stand-in for a real platform: accepts Escort goals and 'walks' the grid route at a fixed speed.
It starts at the map's `start` place, plans with the routing A* from where it is (a cancelled escort leaves it
mid-route), reports the route's remaining metres as feedback and publishes its grid cell on `robot/grid_cell`
(geometry_msgs/Point, x/y = column/row, latched) for the demo's map. The real adapter (Unitree G1) exposes the same
`robot/escort` action."""
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.action import Escort
from rcpt_routing.astar import astar

from .mock_walk import walk_state


class MockRobot(Node):
    def __init__(self):
        super().__init__('mock_robot')
        self.declare_parameter('map_file', '')
        self.declare_parameter('walk_speed_mps', 1.0)
        self._map = load_floor_map(self.get_parameter('map_file').value)
        self._cell = self._map.places[self._map.start]
        self._cell_pub = self.create_publisher(
            Point, 'robot/grid_cell', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._publish_cell()
        # Reentrant + multi-threaded executor so cancel requests are handled while a goal is walking.
        self._server = ActionServer(self, Escort, 'robot/escort', self._execute,
                                    cancel_callback=lambda _: CancelResponse.ACCEPT,
                                    callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'mock robot ready at {self._map.start}')

    def _publish_cell(self):
        self._cell_pub.publish(Point(x=float(self._cell[0]), y=float(self._cell[1])))

    def _execute(self, goal_handle):
        place = self._map.resolve(goal_handle.request.destination)
        path = astar(self._map.grid, self._cell, self._map.places[place]) if place else None
        if path is None:
            goal_handle.abort()
            return Escort.Result(success=False, message=f'no route to {goal_handle.request.destination!r}')
        speed, res = float(self.get_parameter('walk_speed_mps').value), self._map.resolution_m
        self.get_logger().info(f'escorting to {place}: {(len(path) - 1) * res:.0f} m at {speed:.1f} m/s')
        start = time.monotonic()
        while True:
            cell, left = walk_state(path, res, speed, time.monotonic() - start)
            if cell != self._cell:
                self._cell = cell
                self._publish_cell()
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info(f'escort cancelled at cell {cell}')
                return Escort.Result(success=False, message='cancelled')
            fb = Escort.Feedback()
            fb.distance_remaining_m = float(left)
            goal_handle.publish_feedback(fb)
            if left <= 0:
                break
            time.sleep(0.25)
        goal_handle.succeed()
        result = Escort.Result()
        result.success, result.message = True, 'arrived'
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MockRobot()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
