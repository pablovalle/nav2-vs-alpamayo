"""Events on `telemetry/event` (rcpt_msgs/Event): source, kind and a JSON payload, so a new kind of event needs no new
message type. rcpt_telemetry writes them to events.jsonl next to its CSVs; the run bags record the topic.

    self._event = EventPublisher(self, 'asr')
    self._event('dropped', reason='no_wake_word', text=text, language=lang)

`event_json` is the pure part (tested without ROS): numpy scalars and arrays become plain numbers and lists, NaN and
infinities become null (json.dumps would write NaN, which is not JSON), anything else unknown becomes its str()."""
from __future__ import annotations

import json
import math

TOPIC = 'telemetry/event'


def _plain(value):
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set)):
        return [_plain(v) for v in value]
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if hasattr(value, 'tolist'):           # numpy scalar or array
        return _plain(value.tolist())
    return str(value)


def event_json(payload: dict) -> str:
    return json.dumps(_plain(payload), ensure_ascii=False, separators=(',', ':'))


class EventPublisher:
    """Publishes rcpt_msgs/Event on telemetry/event for `node`, stamped now. Never raises: an event must not break the
    node that reports it."""

    def __init__(self, node, source: str, topic: str = TOPIC):
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        from rcpt_msgs.msg import Event
        self._node, self._source, self._msg = node, source, Event
        self._pub = node.create_publisher(Event, topic, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))

    def __call__(self, kind: str, stamp=None, **payload) -> None:
        try:
            msg = self._msg()
            msg.header.stamp = stamp if stamp is not None else self._node.get_clock().now().to_msg()
            msg.source, msg.kind, msg.payload = self._source, kind, event_json(payload)
            self._pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self._node.get_logger().warn(f'event {kind!r} not published: {e}', throttle_duration_sec=30.0)
