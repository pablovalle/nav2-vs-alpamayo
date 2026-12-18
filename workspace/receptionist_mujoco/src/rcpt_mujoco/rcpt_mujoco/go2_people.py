"""Process Go2 scans once their exact transforms are available."""

from collections import deque
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import TransformException

from rcpt_robot_interface.people_tracker_node import PeopleTrackerNode


class Go2PeopleTracker(PeopleTrackerNode):
    def __init__(self):
        super().__init__()
        timeout = float(self.declare_parameter('scan_timeout_s', 0.5).value)
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('scan_timeout_s must be finite and positive')
        self._scan_timeout_ns = round(timeout * 1e9)
        self._pending = deque()
        self._last_processed_ns = None
        self.create_timer(0.02, self._process_scans)

    def _on_scan(self, msg):
        self._pending.append(msg)

    def _lookup(self, frame, stamp):
        try:
            transform = self._tf.lookup_transform(self._frame, frame, stamp).transform
        except TransformException:
            return None
        q = transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return transform.translation.x, transform.translation.y, yaw

    def _process_scans(self):
        now = self.get_clock().now().nanoseconds
        expired, processed = False, False
        while self._pending:
            scan = self._pending[0]
            stamp = Time.from_msg(scan.header.stamp)
            if now - stamp.nanoseconds > self._scan_timeout_ns:
                self._pending.popleft()
                expired = True
                continue
            if not all(self._tf.can_transform(self._frame, frame, stamp)
                       for frame in (scan.header.frame_id, self._base)):
                break
            self._pending.popleft()
            super()._on_scan(scan)
            self._last_processed_ns = stamp.nanoseconds
            processed = True
        stale = self._last_processed_ns is not None and now - self._last_processed_ns > self._scan_timeout_ns
        if not processed and (expired or stale):
            self._publish_wait(True, 'scan transform timeout')


def main():
    rclpy.init()
    node = Go2PeopleTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
