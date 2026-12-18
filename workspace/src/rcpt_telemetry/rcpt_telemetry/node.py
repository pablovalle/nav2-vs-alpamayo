import csv
import json
import time
from pathlib import Path

import psutil
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from rcpt_common.events import TOPIC as EVENT_TOPIC, EventPublisher
from rcpt_msgs.msg import Event, Intent, Say, Transcript

from .processes import ProcessSampler


def event_record(msg: Event) -> dict:
    """One events.jsonl line: when it happened (the event's stamp, s; the wall clock if unstamped), when it was written
    (wall clock), source, kind and the payload (kept as text under `payload_raw` if it is not a JSON object)."""
    now = round(time.time(), 3)
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    rec = {'t': round(stamp, 3) if stamp > 0 else now, 'wall_time': now,
           'source': msg.source, 'kind': msg.kind}
    try:
        payload = json.loads(msg.payload) if msg.payload else {}
    except ValueError:
        payload = None
    if isinstance(payload, dict):
        rec['payload'] = payload
    else:
        rec['payload_raw'] = msg.payload
    return rec


class TelemetryNode(Node):
    """Logs, per interaction, how long each stage took and how long after the speaker stopped it happened (events.csv),
    the machine's totals every second (resources.csv), and every telemetry/event (events.jsonl).
    Power (watts) is not measured yet: add a source here once the measurement method is decided."""

    def __init__(self):
        super().__init__('telemetry')
        self.declare_parameter('out_dir', 'telemetry_out')
        run = Path(self.get_parameter('out_dir').value) / time.strftime('%Y%m%d-%H%M%S')
        run.mkdir(parents=True, exist_ok=True)
        self._events_f = open(run / 'events.csv', 'w', newline='')
        self._events = csv.writer(self._events_f)
        self._events.writerow(['wall_time', 'stage', 'since_end_of_speech_s', 'proc_time_s', 'changed_reason', 'text'])
        self._res_f = open(run / 'resources.csv', 'w', newline='')
        self._res = csv.writer(self._res_f)
        self._res.writerow(['wall_time', 'cpu_percent', 'ram_percent', 'swap_percent'])
        self._jsonl = open(run / 'events.jsonl', 'a', buffering=1)
        self.create_subscription(Transcript, 'asr/transcript', lambda m: self._log('asr', m, m.text, m.proc_time_s), 10)
        self.create_subscription(Intent, 'nlu/intent_raw', lambda m: self._log('nlu', m, m.action, m.proc_time_s), 10)
        self.create_subscription(Intent, 'safety/intent',
                                 lambda m: self._log('safety', m, m.action, m.proc_time_s, m.reason), 10)
        self.create_subscription(Say, 'dialogue/say', lambda m: self._log('say', m, m.text), 10)
        self.create_subscription(Event, EVENT_TOPIC, self._on_event,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(1.0, self._sample)
        self.get_logger().info(f'logging to {run}')

    def _log(self, stage, msg, text, proc=0.0, reason=''):
        since = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        self._events.writerow([f'{time.time():.3f}', stage, f'{since:.3f}', f'{proc:.3f}', reason, text])
        self._events_f.flush()

    def _on_event(self, msg: Event):
        try:
            self._jsonl.write(json.dumps(event_record(msg), ensure_ascii=False) + '\n')
        except OSError as e:
            self.get_logger().warn(f'events.jsonl: {e}', throttle_duration_sec=30.0)

    def _sample(self):
        self._res.writerow([f'{time.time():.3f}', psutil.cpu_percent(), psutil.virtual_memory().percent,
                            psutil.swap_memory().percent])
        self._res_f.flush()

    def close(self):
        for f in (self._events_f, self._res_f, self._jsonl):
            f.close()


class ResourceMonitor(Node):
    """Publishes a `resources` event every `period_s`: this machine's RAM, swap and CPU, and per process for the watched
    servers (processes.WATCH) plus the `top` largest others. One runs wherever the pipeline runs (pipeline.launch.py)
    and one on the robot half when the pipeline runs elsewhere (g1_robot.launch.py pipeline:=false)."""

    def __init__(self):
        super().__init__('resource_monitor')
        self.declare_parameter('period_s', 5.0)
        self.declare_parameter('top', 8)
        self._sampler = ProcessSampler(top=int(self.get_parameter('top').value))
        self._event = EventPublisher(self, 'resource_monitor')
        self.create_timer(float(self.get_parameter('period_s').value), lambda: self._event('resources',
                                                                                          **self._sampler.sample()))
        self.get_logger().info(f'resource events every {self.get_parameter("period_s").value} s on {self._sampler.host}')


def _spin(node):
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryNode()
    _spin(node)
    node.close()
    node.destroy_node()
    rclpy.try_shutdown()


def monitor_main(args=None):
    rclpy.init(args=args)
    node = ResourceMonitor()
    _spin(node)
    node.destroy_node()
    rclpy.try_shutdown()
