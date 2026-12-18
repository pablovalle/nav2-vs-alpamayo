"""Costmaps for the RViz view (`make demo GUI=1`), reduced to what matters: obstacles and costly areas.

Nav2's costmaps paint every free cell and the whole inflation gradient; this node republishes them with every cell
below `min_cost` (0-100, as in the OccupancyGrid; default 25 = roughly where the inflation gradient starts to bias the
planner) and every unknown cell set to free, so RViz draws only the lethal cells, the inscribed band and the costly
part of the inflation. /global_costmap/costmap -> /view/global_costmap, /local_costmap/costmap -> /view/local_costmap.
`global_period_s` / `local_period_s` (default 0 = every update) skip updates that come sooner: for the WiFi view
(foxglove:=true sets 2 s / 1 s; the global costmap is ~200 kB per message).
Logic in `costly_only` (no ROS)."""
from __future__ import annotations

import numpy as np


def costly_only(data, min_cost: int = 25) -> np.ndarray:
    """OccupancyGrid data (int8, -1 unknown, 0-100) -> int8 with every cell below `min_cost`, and every unknown cell, 0."""
    a = np.asarray(data, dtype=np.int8)
    return np.where(a >= min_cost, a, 0).astype(np.int8)


def main(args=None):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    class CostmapView(Node):
        def __init__(self):
            super().__init__('costmap_view')
            self.declare_parameter('min_cost', 25)
            self._last = {}
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            for name in ('global', 'local'):
                period = float(self.declare_parameter(f'{name}_period_s', 0.0).value)
                pub = self.create_publisher(OccupancyGrid, f'/view/{name}_costmap', qos)
                self.create_subscription(OccupancyGrid, f'/{name}_costmap/costmap',
                                         lambda m, p=pub, n=name, s=period: self._on(m, p, n, s), qos)

        def _on(self, msg, pub, name, period):
            now = self.get_clock().now().nanoseconds / 1e9
            if period > 0 and now - self._last.get(name, -1e9) < period:
                return
            self._last[name] = now
            out = OccupancyGrid()
            out.header, out.info = msg.header, msg.info
            out.data = costly_only(msg.data, int(self.get_parameter('min_cost').value)).tolist()
            pub.publish(out)

    rclpy.init(args=args)
    node = CostmapView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
