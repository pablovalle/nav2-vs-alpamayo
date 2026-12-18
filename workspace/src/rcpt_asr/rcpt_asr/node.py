import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rcpt_common.events import EventPublisher
from rcpt_msgs.msg import Transcript, Utterance
from rcpt_nlu.commands import match_command

from .backends import make_backend
from .wake_gate import WakeGate


class AsrNode(Node):
    """Utterance -> Transcript. `asr/typed` (std_msgs/String) bypasses audio (and the wake gate) for development."""

    def __init__(self):
        super().__init__('asr')
        self.declare_parameter('backend', 'none')
        self.declare_parameter('model_size', 'small')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('compute_type', 'int8')
        # Language hint ('' = let the backend detect it). With nemo_server a set language forces that language's model
        # and tag; the demo sets it on /es /eu and clears it on /auto (`ros2 param set /asr language eu`).
        self.declare_parameter('language', '')
        # A detected language sticks for a conversation: the server keeps `prev` unless the new utterance is
        # confidently in another (rcpt_asr/lang_id.py). prev is the dialogue's `dialogue/language` (the visitor's
        # language during a guide or within its conversation_s, '' otherwise); without a dialogue node, the last
        # transcript's language for language_memory_s.
        self.declare_parameter('language_memory_s', 30.0)
        self._last_lang, self._last_lang_t = '', 0.0
        self._conv_lang = None   # None until the dialogue publishes
        self.create_subscription(String, 'dialogue/language', self._on_conv_lang,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.declare_parameter('url', 'http://127.0.0.1:8081')   # nemo_server
        # Spoken transcripts pass only if they contain a wake word or follow one within wake_window_s (wake_gate.py);
        # comma-separated, '' = no gate.
        self.declare_parameter('wake_words', '')
        self.declare_parameter('wake_window_s', 10.0)
        self._gate = WakeGate(tuple(self.get_parameter('wake_words').value.split(',')),
                              self.get_parameter('wake_window_s').value)
        backend = self.get_parameter('backend').value
        kw = {} if backend == 'none' else dict(
            model_size=self.get_parameter('model_size').value, device=self.get_parameter('device').value,
            compute_type=self.get_parameter('compute_type').value, url=self.get_parameter('url').value)
        self._backend = make_backend(backend, **kw)
        self._pub = self.create_publisher(Transcript, 'asr/transcript', 10)
        # telemetry/event: phrases dropped here (no wake word, empty) and each language decision with its evidence
        self._event = EventPublisher(self, 'asr')
        self.create_subscription(Utterance, 'audio_in/utterance', self._on_utterance, 10)
        self.create_subscription(String, 'asr/typed', self._on_typed, 10)
        self.get_logger().info(f'asr ready (backend={backend}, wake words: {", ".join(self._gate.words) or "none"})')

    def _on_conv_lang(self, msg: String):
        self._conv_lang = msg.data

    def _prev_language(self, now: float) -> str:
        if self._conv_lang is not None:
            return self._conv_lang
        recent = now - self._last_lang_t < self.get_parameter('language_memory_s').value
        return self._last_lang if recent else ''

    def _on_utterance(self, msg: Utterance):
        if self._backend is None:
            self.get_logger().warn('asr backend is "none": ignoring audio (use asr/typed or set backend)')
            return
        t0 = time.monotonic()
        prev = self._prev_language(t0)
        try:
            text, lang, conf = self._backend.transcribe(np.asarray(msg.samples, dtype=np.int16), msg.sample_rate,
                                                        self.get_parameter('language').value, prev=prev)
        except OSError as e:   # nemo_server not running or timed out
            self.get_logger().error(f'asr failed: {e}')
            self._event('dropped', stamp=msg.header.stamp, reason='asr_failed', error=str(e), duration_s=round(msg.duration_s, 2))
            return
        # A stop must not be lost to a wrong language: "para" detected as English comes back from the English model
        # as something else. If the es/eu first pass is a command and the final transcript is not, use the first pass.
        first = getattr(self._backend, 'first_pass', '')
        forced = self.get_parameter('language').value
        detected = lang
        from_first = bool(first and match_command(text, self._gate.words) is None and match_command(first, self._gate.words))
        if from_first:
            self.get_logger().info(f'command {first!r} from the first pass (final [{lang}] {text!r})')
            text, lang = first, prev or lang   # reply in the conversation's language, if there is one
        if text:
            self._event('language', stamp=msg.header.stamp, language=lang, detected=detected, forced=forced, prev=prev,
                        confidence=conf, evidence=getattr(self._backend, 'lid', None), first_pass=first, text=text,
                        command_from_first_pass=from_first)
        out = Transcript()
        out.header, out.text, out.language, out.confidence = msg.header, text, lang, conf
        out.proc_time_s = time.monotonic() - t0
        now = time.monotonic()
        if text and lang:
            self._last_lang, self._last_lang_t = lang, now
        # Commands pass without the name and without waking: "para" must stop an escort.
        passed = bool(text) and (match_command(text, self._gate.words) is not None or self._gate.check(text, now))
        if passed:
            self._pub.publish(out)
        state = 'passed' if passed else 'ignored (no wake word)' if text else 'empty'
        if not passed:
            self._event('dropped', stamp=msg.header.stamp, reason='no_wake_word' if text else 'empty', text=text,
                        language=lang, duration_s=round(msg.duration_s, 2), proc_time_s=round(out.proc_time_s, 3))
        self.get_logger().info(f'heard [{lang or "?"}] {text!r} ({out.proc_time_s:.2f}s): {state}')

    def _on_typed(self, msg: String):
        out = Transcript()
        out.header.stamp = self.get_clock().now().to_msg()
        out.text = msg.data
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = AsrNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
