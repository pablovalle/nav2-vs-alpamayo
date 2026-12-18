import queue

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from rcpt_common.events import EventPublisher
from rcpt_msgs.msg import Utterance

from .vad import Segmenter
from .wake import make_wake_word


class AudioInNode(Node):
    """mic -> [KWS gate] -> VAD segmenter -> Utterance."""

    def __init__(self):
        super().__init__('audio_in')
        self.declare_parameter('sample_rate', 16000)
        self.declare_parameter('source', 'sounddevice')   # sounddevice (device below) | g1_multicast (the G1's mic)
        self.declare_parameter('device', '')
        self.declare_parameter('multicast_iface', 'eth0')  # g1_multicast: the NIC on the robot's network
        self.declare_parameter('vad_threshold', 0.015)
        self.declare_parameter('end_silence_ms', 700)
        self.declare_parameter('noise_ratio', 3.0)
        self.declare_parameter('wake_backend', 'none')
        self.declare_parameter('awake_window_s', 8.0)
        self.declare_parameter('mute_while_speaking', True)   # drop the mic while `tts/speaking` (the robot's own voice)
        self.declare_parameter('mute_tail_s', 0.3)            # ... and this long after it (echo, speaker latency)
        sr = self.get_parameter('sample_rate').value
        self._seg = Segmenter(sample_rate=sr, threshold=self.get_parameter('vad_threshold').value,
                              end_silence_ms=self.get_parameter('end_silence_ms').value,
                              noise_ratio=self.get_parameter('noise_ratio').value)
        self._wake = make_wake_word(self.get_parameter('wake_backend').value)
        self._awake_window = self.get_parameter('awake_window_s').value
        self._awake_until = 0.0
        self._pub = self.create_publisher(Utterance, 'audio_in/utterance', 10)
        self._muted = False
        self._mute_until = 0.0
        self._mute_tail = self.get_parameter('mute_tail_s').value
        if self.get_parameter('mute_while_speaking').value:
            self.create_subscription(Bool, 'tts/speaking', self._on_speaking,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._frames: queue.Queue = queue.Queue()
        # telemetry/event `dropped` (reason while_speaking): what the VAD would have cut out of the mic while it was muted.
        # Not transcribed (mostly the robot's own voice, and the ASR's time is better spent elsewhere): duration and level.
        self._event = EventPublisher(self, 'audio_in')
        self._muted_seg = Segmenter(sample_rate=sr, threshold=self.get_parameter('vad_threshold').value,
                                    end_silence_ms=self.get_parameter('end_silence_ms').value,
                                    noise_ratio=self.get_parameter('noise_ratio').value)

        source = self.get_parameter('source').value
        if source == 'g1_multicast':
            from .g1_mic import GROUP, PORT, RATE, MulticastMic
            if sr != RATE:
                raise ValueError(f'the G1 mic streams {RATE} Hz, sample_rate is {sr}')
            iface = self.get_parameter('multicast_iface').value
            self._stream = MulticastMic(self._seg.frame_samples, self._frames.put, iface=iface)
            where = f'G1 mic {GROUP}:{PORT} on {iface or "any NIC"}'
            self.create_timer(10.0, self._check_stream)
            self._last_packets = 0
        elif source == 'sounddevice':
            import sounddevice as sd  # imported late so the package imports without audio hardware
            device = self.get_parameter('device').value or None
            self._stream = sd.InputStream(samplerate=sr, channels=1, dtype='float32', device=device,
                                          blocksize=self._seg.frame_samples,
                                          callback=lambda indata, *_: self._frames.put(indata[:, 0].copy()))
            where = f'device {device or "default"}'
        else:
            raise ValueError(f'unknown audio source {source!r}')
        self._stream.start()
        self.create_timer(0.02, self._drain)
        self.get_logger().info(f'listening at {sr} Hz on {where} (wake={self.get_parameter("wake_backend").value})')

    def _check_stream(self):
        # the G1 streams only in the voice assistant's wake-up mode: say so when nothing arrives
        n = self._stream.packets
        if n == self._last_packets:
            self.get_logger().warn('no packets from the G1 mic for 10 s: put the voice assistant in wake-up mode '
                                   '(remote) and check the robot network')
        self._last_packets = n

    def _on_speaking(self, msg: Bool):
        # no barge-in while the robot talks: "stop" has to wait until it is done
        if msg.data and not self._muted:
            if self._seg.in_speech:
                self._event('dropped', reason='cut_by_speaking', duration_s=round(self._seg.buffered_s, 2))
            self._seg.reset()   # drop a segment that the robot's voice opened
            self._muted_seg.reset()
        self._muted = msg.data
        if not msg.data:
            self._mute_until = self.get_clock().now().nanoseconds / 1e9 + self._mute_tail

    def _drain(self):
        now = self.get_clock().now().nanoseconds / 1e9
        while True:
            try:
                frame = self._frames.get_nowait()
            except queue.Empty:
                return
            if self._muted or now < self._mute_until:
                audio = self._muted_seg.process(frame)
                if audio is not None:
                    self._event('dropped', reason='while_speaking', duration_s=round(len(audio) / self._seg.sample_rate, 2),
                                rms=round(float(np.sqrt(np.mean(np.square(audio)))), 4),
                                peak=round(float(np.max(np.abs(audio))), 3), tts_playing=self._muted)
                continue
            if self._muted_seg.in_speech:   # unmuted mid-segment: report the part heard while muted
                self._event('dropped', reason='while_speaking', duration_s=round(self._muted_seg.buffered_s, 2),
                            partial=True)
                self._muted_seg.reset()
            if self._wake.process(frame):
                self._awake_until = now + self._awake_window
            if not (self._wake.always_open or now < self._awake_until):
                continue
            audio = self._seg.process(frame)
            if audio is not None:
                self._publish(audio)

    def _publish(self, audio: np.ndarray):
        msg = Utterance()
        # t0 of the latency clock is when the speaker stopped, not when the VAD noticed.
        msg.header.stamp = (self.get_clock().now() - Duration(seconds=self._seg.end_silence_s)).to_msg()
        msg.sample_rate = self._seg.sample_rate
        msg.samples = (np.clip(audio, -1, 1) * 32767).astype(np.int16).tolist()
        msg.duration_s = len(audio) / self._seg.sample_rate
        self._pub.publish(msg)
        self.get_logger().info(f'utterance {msg.duration_s:.1f}s')


def main(args=None):
    rclpy.init(args=args)
    node = AudioInNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node._stream.stop()
    node.destroy_node()
    rclpy.try_shutdown()
