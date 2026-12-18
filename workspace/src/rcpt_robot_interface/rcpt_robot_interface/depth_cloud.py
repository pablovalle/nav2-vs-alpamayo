"""Depth image -> a small PointCloud2 for Nav2's obstacle layer (the G1's head RealSense D435i, looking ~56 deg down).

The cloud is published in `base_footprint` with the robot's own body cut out (`body_radius_m`, 0.45 m around the base:
on 2026-11-12 the camera saw the G1's hands hanging in front of its hips, 71 points at x 0.1, y +-0.25, z 0.6 m, which would
have been two obstacles inside the footprint; the LiDAR drops its own body the same way, range_min).

realsense2_camera's own point cloud needs the colour stream; this node only needs the depth image and its camera_info:
every `step`-th pixel (default 6: 640x480 -> 107x80), points between `min_m` and `max_m` in the camera's optical frame
(x right, y down, z forward), moved to `base_footprint` through TF (camera_link -> base_footprint, g1_robot.launch.py). Nav2
does the height filtering (`min_obstacle_height`), so the floor is dropped there. Logic in `depth_to_points` and `drop_body`."""
from __future__ import annotations

from functools import lru_cache

import numpy as np


@lru_cache(maxsize=4)
def _rays(shape: tuple[int, int], step: int, fx: float, fy: float, cx: float, cy: float):
    """Normalised ray directions (x/z, y/z) of the sampled pixels; cached, the camera's geometry does not change."""
    v, u = np.mgrid[0:shape[0]:step, 0:shape[1]:step]
    return ((u - cx) / fx).astype(np.float32), ((v - cy) / fy).astype(np.float32)


def depth_to_points(depth: np.ndarray, fx: float, fy: float, cx: float, cy: float, step: int = 4,
                    min_m: float = 0.2, max_m: float = 3.0, scale: float = 0.001) -> np.ndarray:
    """Z16 depth image (rows, cols; 0 = no return) -> (N, 3) float32 optical-frame points in metres."""
    xn, yn = _rays(depth.shape, step, fx, fy, cx, cy)
    z = depth[::step, ::step].astype(np.float32) * scale
    ok = (z >= min_m) & (z <= max_m)
    z = z[ok]
    return np.stack([xn[ok] * z, yn[ok] * z, z], axis=1)


def drop_body(points: np.ndarray, radius_m: float) -> np.ndarray:
    """Points (N, 3) in the base frame without those within `radius_m` of the base (horizontally, at any height)."""
    return points[np.hypot(points[:, 0], points[:, 1]) >= radius_m]


def above_floor(points: np.ndarray, min_z: float, max_z: float) -> np.ndarray:
    """Points (N, 3) in the base frame (z up from the floor) between `min_z` and `max_z`: what Nav2 takes as obstacles."""
    return points[(points[:, 2] >= min_z) & (points[:, 2] <= max_z)]


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.duration import Duration
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
    from tf2_ros import Buffer, TransformListener

    from .lio_odom_math import quat_to_matrix

    class DepthCloud(Node):
        def __init__(self):
            super().__init__('depth_cloud')
            for name, default in [('depth_topic', '/camera/camera/depth/image_rect_raw'),
                                  ('info_topic', '/camera/camera/depth/camera_info'), ('step', 6),
                                  ('min_m', 0.2), ('max_m', 3.0), ('output_frame', 'base_footprint'),
                                  ('body_radius_m', 0.45), ('obstacle_min_z', 0.20), ('obstacle_max_z', 1.4)]:
                self.declare_parameter(name, default)
            self.p = lambda n: self.get_parameter(n).value  # noqa: E731
            self._k = None
            self._tf = Buffer()
            TransformListener(self._tf, self)
            self.create_subscription(CameraInfo, self.p('info_topic'), self._on_info, qos_profile_sensor_data)
            self.create_subscription(Image, self.p('depth_topic'), self._on_depth, qos_profile_sensor_data)
            self._pub = self.create_publisher(PointCloud2, 'depth/points', qos_profile_sensor_data)
            # only the points Nav2 takes as obstacles (above the floor band), for the RViz view
            self._obstacle_pub = self.create_publisher(PointCloud2, 'depth/obstacles', qos_profile_sensor_data)

        def _on_info(self, msg):
            self._k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

        def _on_depth(self, msg):
            if self._k is None or msg.encoding != '16UC1':
                return
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            pts = depth_to_points(depth, *self._k, step=int(self.p('step')), min_m=float(self.p('min_m')),
                                  max_m=float(self.p('max_m')))
            frame = self.p('output_frame')
            try:
                t = self._tf.lookup_transform(frame, msg.header.frame_id, Time(), Duration(seconds=0.2)).transform
            except Exception:   # noqa: BLE001 - TF not up yet: skip this frame
                self.get_logger().warn(f'no transform {msg.header.frame_id} -> {frame} yet', throttle_duration_sec=10.0)
                return
            rot = quat_to_matrix(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
            pts = (pts @ rot.T + [t.translation.x, t.translation.y, t.translation.z]).astype(np.float32)
            pts = drop_body(pts, float(self.p('body_radius_m')))
            self._pub.publish(self._cloud(msg.header, frame, pts))
            self._obstacle_pub.publish(self._cloud(msg.header, frame, above_floor(
                pts, float(self.p('obstacle_min_z')), float(self.p('obstacle_max_z')))))

        @staticmethod
        def _cloud(header, frame, pts):
            out = PointCloud2()
            out.header = header
            out.header.frame_id = frame
            out.height, out.width = 1, len(pts)
            out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate('xyz')]
            out.is_bigendian, out.point_step, out.row_step = False, 12, 12 * len(pts)
            out.is_dense = True
            out.data = pts.tobytes()
            return out

    rclpy.init(args=args)
    node = DepthCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
