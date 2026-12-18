"""Text stand-in for the microphone and speaker: type what a visitor says, read what the robot answers.

Publishes each line as a Transcript (the ASR's output, with the language set) and prints `safety/intent`
(what the robot understood), `dialogue/say` (what it would say) and escort progress. Run it next to the
pipeline launch (`make demo` does both). `/es`, `/en`, `/eu` switch the visitor's language (and the ASR's, for
spoken input: `make demo VOICE=1`, whose transcripts are printed as heard with the language they were tagged with);
`/auto` lets the ASR detect the spoken language again (typed lines keep theirs; the default at start, `--asr-lang`); `/llm` toggles the conversation backend
(what the robot can only answer with a fixed phrase goes to an LLM, rcpt_conversation), `/llm cloud` / `/llm local` turn
it on with the cloud model or the local one (the Latxa on the Orin's llama-server; conversation local_url), `/llm off`
turns it off; on the G1
`/relocalize [radius_m]` searches for the robot's pose on the map when it is lost (localization_watch: x, y within the
radius, default 2 m, all headings; the best clear pose goes to /initialpose; say "stop" first, the robot must stand
still); `/level` measures the floor under the robot again (lio_odom: the LiDAR mount's height and tilt from the floor
in the next raw scans, e.g. after the robot stood up again or when the floor shows up in /scan; robot standing still);
Ctrl-D quits.
With the mock robot it also prints the floor (the routing node's map file) at start and whenever the robot moves to
another cell: '#' wall, 'T' place, 'R' robot."""
import argparse
from contextlib import suppress
import readline  # noqa: F401  (line editing and history for input())
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from rcl_interfaces.srv import GetParameters, SetParameters
from std_srvs.srv import Trigger

from rcpt_common.floor_map import load_floor_map, render_ascii
from rcpt_msgs.action import Escort
from rcpt_msgs.msg import Intent, Say, Transcript
from rcpt_msgs.srv import Relocalize

LANGUAGES = ('en', 'es', 'eu')
DIM, BOLD, RESET = '\033[2m', '\033[1m', '\033[0m'


class DemoCli(Node):
    def __init__(self, language: str, color: bool):
        super().__init__('demo_cli')
        self.language = language
        self._tty = sys.stdout.isatty()
        self._c = (lambda code: code) if color and self._tty else (lambda code: '')
        self._pub = self.create_publisher(Transcript, 'asr/transcript', 10)
        self.create_subscription(Transcript, 'asr/transcript', self._on_transcript, 10)
        self.create_subscription(Intent, 'safety/intent', self._on_intent, 10)
        self.create_subscription(Say, 'dialogue/say', self._on_say, 10)
        self.create_subscription(Escort.Impl.FeedbackMessage, 'robot/escort/_action/feedback', self._on_feedback, 10)
        self._last_feedback = 0.0
        self._asr_params = self.create_client(SetParameters, 'asr/set_parameters')
        self._routing_params = self.create_client(GetParameters, 'routing/get_parameters')
        self._dialogue_params = self.create_client(SetParameters, 'dialogue/set_parameters')
        self._dialogue_get = self.create_client(GetParameters, 'dialogue/get_parameters')
        self._conv_params = self.create_client(SetParameters, 'conversation/set_parameters')
        self._conv_get = self.create_client(GetParameters, 'conversation/get_parameters')
        self._relocalize = self.create_client(Relocalize, 'localization/relocalize')
        self._level = self.create_client(Trigger, 'robot/level_floor')
        self.create_subscription(String, 'robot/floor_level', self._on_floor_level, 10)
        self.create_subscription(Bool, 'conversation/active', self._on_conversation,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._in_conversation = None
        self._map, self._cell = None, None
        self.create_subscription(String, 'robot/odom_reset', self._on_odom_reset, 10)
        self._fit = None
        self.create_subscription(Float32, 'localization/fit', lambda m: setattr(self, '_fit', m.data), 10)
        self.create_subscription(String, 'localization/status', self._on_localization, 10)
        self.create_subscription(Point, 'robot/grid_cell', self._on_cell,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def load_map(self, timeout_s: float = 2.0):
        """The map the routing node uses, so the drawing matches the directions; prints it once."""
        if not self._routing_params.wait_for_service(timeout_sec=timeout_s):
            return
        future = self._routing_params.call_async(GetParameters.Request(names=['map_file']))
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if future.done() and future.result().values:
            self._map = load_floor_map(future.result().values[0].string_value)
            self._print_map()

    def _print_map(self):
        cell = self._cell or self._map.places[self._map.start]
        self._print(render_ascii(self._map, cell))

    def _on_cell(self, msg: Point):
        cell = (int(msg.x), int(msg.y))
        if cell != self._cell:
            self._cell = cell
            if self._map is not None:
                self._print_map()

    def set_language(self, language: str):
        # Typed lines are tagged with this language; spoken ones too (the ASR is forced to it) until /auto.
        self.language = language
        self.set_asr_language(language)

    def set_asr_language(self, language: str):
        if self._asr_params.service_is_ready():
            req = SetParameters.Request(parameters=[Parameter('language', value=language).to_parameter_msg()])
            self._asr_params.call_async(req)

    def _call(self, client, req, timeout_s: float = 2.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            return None
        future = client.call_async(req)
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        return future.result() if future.done() else None

    def conversation_enabled(self) -> bool | None:
        res = self._call(self._dialogue_get, GetParameters.Request(names=['conversation']))
        return res.values[0].bool_value if res and res.values else None

    def set_conversation(self, on: bool) -> bool:
        req = SetParameters.Request(parameters=[Parameter('conversation', value=on).to_parameter_msg()])
        res = self._call(self._dialogue_params, req)
        return bool(res and res.results and res.results[0].successful)

    def conversation_backend(self) -> tuple[str, str] | None:
        """(backend, its URL) of the conversation node, None if it does not answer."""
        res = self._call(self._conv_get, GetParameters.Request(names=['backend', 'base_url', 'local_url']))
        if not res or len(res.values) < 3:
            return None
        backend = res.values[0].string_value
        return backend, res.values[2 if backend == 'local' else 1].string_value

    def set_conversation_backend(self, backend: str) -> str:
        """'' on success, else why not."""
        req = SetParameters.Request(parameters=[Parameter('backend', value=backend).to_parameter_msg()])
        res = self._call(self._conv_params, req)
        if not res or not res.results:
            return 'could not reach the conversation node'
        return '' if res.results[0].successful else res.results[0].reason

    def llm_status(self) -> str:
        on = self.conversation_enabled()
        if on is None:
            return 'unknown (no dialogue node)'
        backend = self.conversation_backend()
        model = f'{backend[0]}, {backend[1]}' if backend else 'no conversation node'
        return f'{"on" if on else "off"} ({model})'

    def relocalize(self, radius_m: float = 0.0) -> bool:
        """Asks localization_watch for a pose search; the answer is printed when it comes (the search takes ~1-3 s)."""
        if not self._relocalize.wait_for_service(timeout_sec=2.0):
            return False
        future = self._relocalize.call_async(Relocalize.Request(radius_m=float(radius_m)))
        future.add_done_callback(self._on_relocalized)
        return True

    def _on_relocalized(self, future):
        # a search that ran reports itself on localization/status (printed by _on_localization); only say why none ran
        res = future.result()
        if res is None or res.message.startswith('no search'):
            self._print(f'{self._c(BOLD)}  [relocalise: {res.message if res else future.exception()}]{self._c(RESET)}')

    def level_floor(self) -> str | None:
        """Asks lio_odom to measure the floor again; the result comes on robot/floor_level (~1 s)."""
        res = self._call(self._level, Trigger.Request())
        return None if res is None else res.message

    def _on_floor_level(self, msg: String):
        self._print(f'{self._c(BOLD)}  [{msg.data}]{self._c(RESET)}')

    def _on_conversation(self, msg: Bool):
        if self._in_conversation is not None and msg.data != self._in_conversation:
            self._print(f'{self._c(DIM)}  [llm conversation {"started" if msg.data else "ended"}]{self._c(RESET)}')
        self._in_conversation = msg.data

    def pipeline_ready(self) -> bool:
        # The NLU subscribes once its model is ready (telemetry listens on the topic too, so count only the NLU).
        return any(i.node_name == 'nlu' for i in self.get_subscriptions_info_by_topic('asr/transcript'))

    def send(self, text: str):
        msg = Transcript()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.text, msg.language, msg.confidence = text, self.language, 1.0
        self._pub.publish(msg)

    def _print(self, line: str):
        # Replies arrive while input() waits: clear the prompt line, print, then redraw prompt + typed text.
        if not self._tty:
            return print(line, flush=True)
        sys.stdout.write(f'\r\033[K{line}\n{prompt(self.language)}{readline.get_line_buffer()}')
        sys.stdout.flush()

    def _since(self, stamp) -> float:
        return (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9

    def _on_transcript(self, msg: Transcript):
        if msg.proc_time_s > 0:   # from the ASR, not typed here
            self._print(f'{self._c(DIM)}  [heard [{msg.language or "?"}]: {msg.text!r}, asr {msg.proc_time_s:.1f}s]'
                        f'{self._c(RESET)}')

    def _on_intent(self, msg: Intent):
        what = msg.action + (f' -> {msg.destination}' if msg.destination else '')
        what += ' (llm)' if msg.source == 'conversation' else ''
        why = f' ({msg.reason})' if msg.reason else ''
        self._print(f'{self._c(DIM)}  [understood: {what}{why}, {self._since(msg.header.stamp):.1f}s]{self._c(RESET)}')

    def _on_say(self, msg: Say):
        self._print(f'{self._c(BOLD)}robot [{msg.language or "?"}]: {msg.text}{self._c(RESET)}')

    def _on_odom_reset(self, msg: String):
        self._print(f'{self._c(BOLD)}  [odometry reset: {msg.data}]{self._c(RESET)}')

    def _on_localization(self, msg: String):
        self._print(f'{self._c(BOLD)}  [localisation {msg.data}]{self._c(RESET)}')

    def _on_feedback(self, msg):
        now = time.monotonic()
        if now - self._last_feedback >= 2.0:
            self._last_feedback = now
            fit = '' if self._fit is None else f', map fit {self._fit:.0%}'
            self._print(f'{self._c(DIM)}  [walking: {msg.feedback.distance_remaining_m:.1f} m left{fit}]{self._c(RESET)}')


def prompt(language: str) -> str:
    return f'you [{language}]> '


def main(args=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lang', default='en', choices=LANGUAGES, help='language typed lines are tagged with at start')
    ap.add_argument('--asr-lang', default='auto', choices=('auto',) + LANGUAGES,
                    help="spoken language at start: 'auto' (default) lets the ASR detect it, as /auto")
    ap.add_argument('--no-color', action='store_true')
    ap.add_argument('--wait-s', type=float, default=180.0, help='how long to wait for the NLU to come up')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init(args=args)
    node = DemoCli(a.lang, color=not a.no_color)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        with suppress(ExternalShutdownException):
            executor.spin()

    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()

    print('waiting for the NLU...', flush=True)
    deadline = time.monotonic() + a.wait_s
    while not node.pipeline_ready() and time.monotonic() < deadline:
        time.sleep(0.2)
    if not node.pipeline_ready():
        print('the NLU is not listening on asr/transcript: is the pipeline running? (make run)', file=sys.stderr)
    node._asr_params.wait_for_service(timeout_sec=2.0)
    node.load_map()
    node.set_asr_language('' if a.asr_lang == 'auto' else a.asr_lang)
    print(f'typed lines: [{node.language}], spoken: {a.asr_lang}')
    print('Type what a visitor says. /en /es /eu switch language, /auto detects spoken language, '
          f'/llm [cloud|local|off] the LLM conversation (now {node.llm_status()}), '
          '/relocalize [radius_m] searches for the pose when the robot is lost (G1), /level measures the floor again '
          '(G1), Ctrl-D quits.')
    try:
        while True:
            text = input(prompt(node.language)).strip()
            if text[1:] in LANGUAGES and text.startswith('/'):
                node.set_language(text[1:])
            elif text == '/auto':
                node.set_asr_language('')
                print(f'the ASR now detects the spoken language (typed lines stay [{node.language}])')
            elif text in ('/llm', '/llm on', '/llm off', '/llm cloud', '/llm local'):
                arg = text[5:]
                if arg in ('cloud', 'local'):
                    why = node.set_conversation_backend(arg)
                    if why:
                        print(f'cannot use the {arg} model: {why}')
                        continue
                on = arg != 'off' and (arg != '' or not node.conversation_enabled())
                if node.set_conversation(on):
                    print(f'LLM conversation {node.llm_status()}' + (
                        ': what the robot can only answer with a fixed phrase goes to the LLM' if on
                        else ': fixed phrases only'))
                else:
                    print('could not reach the dialogue node')
            elif text == '/level':
                answer = node.level_floor()
                print(answer or 'no robot/level_floor service: only on the G1 with RKO-LIO (make demo ROBOT=g1|orin)')
            elif text and text.split()[0] == '/relocalize':
                try:
                    radius = float(text.split()[1]) if len(text.split()) > 1 else 0.0
                except ValueError:
                    print('usage: /relocalize [radius_m]')
                    continue
                if node.relocalize(radius):
                    print(f'searching for the pose within {f"{radius:g} m" if radius > 0 else "the default radius"} '
                          '(the robot must stand still)...')
                else:
                    print('no localization/relocalize service: only on the G1 (make demo ROBOT=g1|orin)')
            elif text.startswith('/'):
                print(f'unknown command {text!r}: /{" /".join(LANGUAGES)} switch language, /auto detects spoken '
                      'language, /llm [cloud|local|off] the LLM conversation (cloud model, the local one, or none), /relocalize [radius_m] searches for the '
                      "robot's pose when it is lost, /level measures the floor again, Ctrl-D quits")
            elif text:
                node.send(text)
    except (EOFError, KeyboardInterrupt):
        print()
    executor.shutdown()
    spinner.join(timeout=2.0)   # destroying the node while it spins aborts in rclpy's C++ layer
    node.destroy_node()
    rclpy.try_shutdown()
