import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.msg import Intent, Transcript

from .backends import RuleBackend, make_backend, map_places
from rcpt_common.semantic import route_hint
from rcpt_common.name_match import canonicalize

from .commands import match_answer, match_command, strip_address
from .schema import ParsedIntent, parse_intent_json


class NluNode(Node):
    def __init__(self):
        super().__init__('nlu')
        self.declare_parameter('map_file', '')
        self.declare_parameter('backend', 'rule')
        self.declare_parameter('llama_url', 'http://127.0.0.1:8080')
        self.declare_parameter('robot_name', 'Robot')
        fm = load_floor_map(self.get_parameter('map_file').value)
        self._ambiguities = fm.ambiguities
        self._answer_rule = RuleBackend()
        # Offer the model every user-facing name, not just ids, so "biblioteca" can be copied verbatim.
        self._place_names = sorted({n for n in (*fm.places, *fm.aliases) if n})
        self._backend = make_backend(self.get_parameter('backend').value,
                                     self.get_parameter('llama_url').value, map_places(fm), fm.ambiguities)
        self._pub = self.create_publisher(Intent, 'nlu/intent_raw', 10)
        # While the conversation backend holds a conversation, its turns go there without the local model.
        self._conversation = False
        self._confirming = False   # the dialogue waits for yes/no to "Do you mean ...?" (dialogue/confirming, latched)
        self.create_subscription(Bool, 'dialogue/confirming', self._on_confirming,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._turn_pub = self.create_publisher(Transcript, 'conversation/user_turn', 10)
        self.create_subscription(Bool, 'conversation/active', self._on_conversation,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        system = self._backend.system_prompt(self._place_names)
        if system:
            self.get_logger().info(f'system prompt:\n{system}')
        if hasattr(self._backend, 'warm'):
            # Before subscribing, so the first utterance does not time out (and demo_cli waits for this subscription).
            self.get_logger().info('processing the model prompt prefix...')
            try:
                self._backend.warm(self._place_names)
            except Exception as exc:  # server not up yet: the first utterance will try again
                self.get_logger().warn(f'could not prepare the prompt prefix: {exc}')
        self.create_subscription(Transcript, 'asr/transcript', self._on_transcript, 10)
        self.get_logger().info(f"nlu ready (backend={self.get_parameter('backend').value})")

    def _on_confirming(self, msg: Bool):
        self._confirming = msg.data

    def _on_conversation(self, msg: Bool):
        self._conversation = msg.data

    def _on_transcript(self, msg: Transcript):
        t0 = time.monotonic()
        name = self.get_parameter('robot_name').value
        names = ('robot', name)
        heard = canonicalize(msg.text, names)   # "y ziar, para" -> "itziar, para" (the ASR misspells the name)
        command = match_command(heard, (name,))   # stop/resume never wait on the network
        if not command and self._confirming:
            command = match_answer(heard, (name,))   # yes/no to the robot's "Do you mean ...?"
        if not command and self._conversation:
            return self._turn_pub.publish(msg)
        if command:
            parsed = ParsedIntent(command, valid=True)
        else:
            try:
                text = strip_address(heard, names)
                if text == heard:   # no name to strip: keep the words as heard
                    text = msg.text
                hint = route_hint(text, self._place_names, self._ambiguities)
                if self._confirming:
                    # Preserve the raw answer for the dialogue's pending action;
                    # stopping and bare yes/no were handled above, independently
                    # of the learned backend and its network latency.
                    baseline = parse_intent_json(self._answer_rule.infer(text, self._place_names))
                    parsed = baseline if baseline.action == 'abuse' else ParsedIntent('answer', valid=True)
                elif hint:
                    parsed = ParsedIntent(*hint, valid=True)
                else:
                    parsed = parse_intent_json(self._backend.infer(text, self._place_names))
            except Exception as exc:  # backend down, timeout, ...
                self.get_logger().error(f'nlu backend failed: {exc}')
                parsed = parse_intent_json('')
        out = Intent()
        out.header = msg.header
        out.action, out.destination, out.query, out.item = parsed.action, parsed.destination, parsed.query, parsed.item
        out.language, out.raw_text = msg.language, msg.text
        out.reason = '' if parsed.valid else 'unparseable model output'
        out.proc_time_s = time.monotonic() - t0
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = NluNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
