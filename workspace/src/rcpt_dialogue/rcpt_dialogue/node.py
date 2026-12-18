import rclpy
from geometry_msgs.msg import Point
from rclpy.action import ActionClient
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time

from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.action import Escort
from rcpt_msgs.msg import Intent, Say
from rcpt_msgs.srv import PlanRoute

from .fsm import CancelGuide, Config, DialogueFSM, GiveDirections, HandOver, StartGuide, State
from .fsm import Say as SayEffect
from .strings import join_steps, phrase, place_forms
from .context import DestinationContext, Question, Resolution


class DialogueNode(Node):
    """ROS shell around DialogueFSM: turns topics/action results into events and executes the effects."""

    def __init__(self):
        super().__init__('dialogue')
        self.declare_parameter('map_file', '')
        self.declare_parameter('origin', 'entrance')   # where directions start until the robot reports its cell
        self.declare_parameter('default_language', 'en')
        self.declare_parameter('robot_name', 'Robot')
        self.declare_parameter('greet_cooldown_s', 30.0)
        self.declare_parameter('pause_s', 8.0)
        self.declare_parameter('stop_timeout_s', 60.0)
        self.declare_parameter('repeat_window_s', 20.0)
        self.declare_parameter('conversation_s', 15.0)
        self.declare_parameter('conversation', False)   # hand fixed-phrase labels to rcpt_conversation; settable live
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        floor = load_floor_map(p('map_file')) if p('map_file') else None
        self._place_names = floor.names if floor is not None else {}
        self._destination_context = DestinationContext(floor) if floor is not None else None
        self._map_frame = self.declare_parameter('map_frame', 'map').value
        self._base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._context_pub = self.create_publisher(Intent, 'nlu/intent_raw', 10)
        self._fsm = DialogueFSM(Config(
            default_language=p('default_language'), greet_cooldown_s=p('greet_cooldown_s'),
            pause_s=p('pause_s'), stop_timeout_s=p('stop_timeout_s'), repeat_window_s=p('repeat_window_s'),
            conversation_s=p('conversation_s'), conversation=p('conversation')))
        self.add_on_set_parameters_callback(self._on_params)
        self._route = self.create_client(PlanRoute, 'routing/plan')
        self._escort = ActionClient(self, Escort, 'robot/escort')
        self._say_pub = self.create_publisher(Say, 'dialogue/say', 10)
        # The visitor's language while a conversation is on, '' otherwise (latched): the ASR keeps to it.
        self._lang_pub = self.create_publisher(String, 'dialogue/language',
                                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._published_lang = None
        self._goals = {}          # guide_id -> goal handle, while the goal is running
        self._cancelled = set()   # guide ids cancelled before the server accepted them
        self._cancelling = set()  # do not dispatch a replacement until the old result arrives
        self._deferred_guide = None
        # True while "Do you mean ...?" waits for yes/no (latched): the NLU matches fixed answers only then.
        self._confirming_pub = self.create_publisher(Bool, 'dialogue/confirming',
                                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._confirming = None
        self.create_subscription(Intent, 'safety/intent', self._on_intent, 10)
        # Conversation backend: HandOver -> conversation/start; its failures come back as the original intent.
        self._handover_pub = self.create_publisher(Intent, 'conversation/start', 10)
        self.create_subscription(Intent, 'conversation/fallback', self._on_fallback, 10)
        self.create_subscription(Bool, 'perception/presence', self._on_presence, 10)
        # people_tracker: someone the escort waited for now stands in the way -> "Con permiso"
        self.create_subscription(Empty, 'people/excuse_me', lambda _: self._run(self._fsm.on_excuse_me(self._now())), 10)
        # The robot's grid cell (mock_robot publishes it, latched): directions start from where it is.
        self._robot_cell = None
        self.create_subscription(Point, 'robot/grid_cell', self._on_cell,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.2, self._tick)
        self.get_logger().info('dialogue ready')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_confirming(self):
        confirming = self._fsm.confirming(self._now()) or bool(self._destination_context and self._destination_context.active(self._now()))
        if confirming != self._confirming:
            self._confirming = confirming
            self._confirming_pub.publish(Bool(data=confirming))

    def _tick(self):
        self._run(self._fsm.tick(self._now()))
        self._publish_language()
        self._publish_confirming()

    def _publish_language(self):
        now = self._now()
        lang = (self._destination_context.pending.lang
                if self._destination_context and self._destination_context.active(now)
                else self._fsm.conversation_language(now))
        if lang != self._published_lang:
            self._published_lang = lang
            self._lang_pub.publish(String(data=lang))
            self.get_logger().info(f'conversation language: {lang or "none"}')

    # -- events --------------------------------------------------------------------------------
    def _on_params(self, params):
        for prm in params:
            if prm.name == 'conversation':
                self._fsm.cfg.conversation = bool(prm.value)
                self.get_logger().info(f'conversation backend {"on" if prm.value else "off"}')
        return SetParametersResult(successful=True)

    def _on_intent(self, msg: Intent, handover: bool = True):
        # Intents from the conversation itself (its tool calls) never start another one; nor does a missing node.
        handover = handover and msg.source != 'conversation' and self._handover_pub.get_subscription_count() > 0
        contextual = msg.source in ('dialogue_context', 'dialogue_context_correction')
        if self._destination_context and not contextual:
            try:
                pose = self._tf.lookup_transform(self._map_frame, self._base_frame, Time()).transform.translation
                pose = (pose.x, pose.y)
            except TransformException:
                pose = None
            result = self._destination_context.handle(msg.action, msg.destination, msg.raw_text, msg.language, self._now(), pose)
            if isinstance(result, Question):
                if self._fsm.state in (State.GUIDING, State.PAUSED):
                    stopped = self._fsm.on_intent('stop', '', msg.language, self._now())
                    self._run([e for e in stopped if isinstance(e, CancelGuide)])
                self._say(result.text, result.lang, msg.header.stamp)
                self._publish_language()
                self._publish_confirming()
                return
            if isinstance(result, Resolution):
                # Never dispatch a context-selected destination directly: the
                # existing safety node must canonicalise and authorise it first.
                out = Intent(action=result.action, destination=result.place, language=result.lang,
                             raw_text=msg.raw_text, source='dialogue_context_correction' if result.correction else 'dialogue_context')
                out.header = msg.header
                self._context_pub.publish(out)
                self._publish_confirming()
                return
        before = self._fsm.state
        effects = self._fsm.on_intent(msg.action, msg.destination, msg.language, self._now(), msg.raw_text,
                                      handover and not contextual, replace=msg.source=='dialogue_context_correction')
        if self._destination_context and any(isinstance(e, (StartGuide, GiveDirections)) for e in effects):
            self._destination_context.remember(msg.destination, msg.action, self._now())
        if self._fsm.state is not before:
            self.get_logger().info(f'{before.value} -> {self._fsm.state.value} ({msg.action})')
        self._run(effects, msg.header.stamp)
        self._publish_language()
        self._publish_confirming()

    def _on_fallback(self, msg: Intent):
        self._on_intent(msg, handover=False)

    def _on_presence(self, msg: Bool):
        if msg.data and not (self._destination_context and self._destination_context.active(self._now())):
            self._run(self._fsm.on_presence(self._now()))

    def _on_cell(self, msg: Point):
        self._robot_cell = f'{int(msg.x)},{int(msg.y)}'

    def _guide_finished(self, guide_id: int, success: bool):
        self._goals.pop(guide_id, None)
        self._cancelled.discard(guide_id)
        self._cancelling.discard(guide_id)
        self._run(self._fsm.on_guide_finished(guide_id, success, self._now()))
        if not self._cancelling and self._deferred_guide is not None:
            guide, self._deferred_guide = self._deferred_guide, None
            self._start_guide(*guide)

    # -- effects -------------------------------------------------------------------------------
    def _run(self, effects, stamp=None):
        for eff in effects:
            match eff:
                case SayEffect(key, lang, place):
                    if key == 'guide_done' and self._destination_context:
                        self._destination_context.arrived(place, self._now())
                    self._say(self._phrase(lang, key, place, name=self.get_parameter('robot_name').value),
                              lang, stamp)
                case GiveDirections(place, lang):
                    self._directions(place, lang, stamp)
                case StartGuide(guide_id, place):
                    self._start_guide(guide_id, place)
                case CancelGuide(guide_id):
                    self._cancel_guide(guide_id)
                case HandOver(label, text, lang, guide):
                    self._hand_over(label, text, lang, guide, stamp)

    def _phrase(self, lang: str, key: str, place: str, **kw) -> str:
        return phrase(lang, key, **place_forms(place or '', self._place_names.get(place, {}), lang), **kw)

    def _say(self, text: str, lang: str, stamp=None):
        out = Say()
        out.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        out.text, out.language = text, lang
        self._say_pub.publish(out)

    def _hand_over(self, label: str, text: str, lang: str, guide: str, stamp):
        out = Intent(action=label, raw_text=text, language=lang, destination=guide)   # destination: the guide's place
        out.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        self._handover_pub.publish(out)

    def _directions(self, place: str, lang: str, stamp):
        # From the robot's cell when the platform reports one (mock_robot; Nav2 does not yet), else from `origin`.
        if not self._route.service_is_ready():
            return self._say(self._phrase(lang, 'no_route', place), lang, stamp)
        req = PlanRoute.Request(origin=self._robot_cell or self.get_parameter('origin').value, destination=place)

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                return self._say(self._phrase(lang, 'no_route', place), lang, stamp)
            if not res.directions:
                return self._say(self._phrase(lang, 'here', place), lang, stamp)
            steps = join_steps(list(res.directions), lang)
            self._say(self._phrase(lang, 'directions', place, steps=steps), lang, stamp)

        self._route.call_async(req).add_done_callback(done)

    def _start_guide(self, guide_id: int, place: str):
        if self._cancelling:
            self._deferred_guide = (guide_id, place)
            return
        if not self._escort.server_is_ready():
            return self._guide_finished(guide_id, False)

        def accepted(fut):
            handle = fut.result()
            if not handle.accepted:
                return self._guide_finished(guide_id, False)
            self._goals[guide_id] = handle
            handle.get_result_async().add_done_callback(
                lambda f: self._guide_finished(guide_id, f.result().result.success))
            if guide_id in self._cancelled:
                self._cancelled.discard(guide_id)
                handle.cancel_goal_async()

        self._escort.send_goal_async(Escort.Goal(destination=place)).add_done_callback(accepted)

    def _cancel_guide(self, guide_id: int):
        if self._deferred_guide is not None and self._deferred_guide[0] == guide_id:
            self._deferred_guide = None
            return
        self._cancelling.add(guide_id)
        handle = self._goals.pop(guide_id, None)
        if handle is None:
            self._cancelled.add(guide_id)
        else:
            handle.cancel_goal_async()


def main(args=None):
    rclpy.init(args=args)
    node = DialogueNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
