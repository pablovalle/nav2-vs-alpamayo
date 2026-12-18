"""Conversation backend (docs/conversation_backend.md): the dialogue hands it an utterance the FSM could only answer with
a fixed phrase (`conversation/start`); it talks with the visitor through an OpenAI-compatible chat API until a tool
call or the end, while `conversation/active` (latched) makes the NLU send it the visitor's turns
(`conversation/user_turn`) instead of running the local model. Tool calls go to `nlu/intent_raw` (source
'conversation'), so safety and the FSM handle them like any intent. Any API failure sends the intent back on
`conversation/fallback` and the FSM says its fixed phrase, as does a session that ends without a word (except abuse).
A hand-over within resume_s of a session that ended in a tool call continues it. Without an API key it falls back
every time. search_knowledge calls rcpt_knowledge's `knowledge/ask`; without an answer the LLM is told nothing was
found. (rcpt_knowledge's `invent` backend makes answers up for demos; this node cannot tell them from real ones.)
Requests run one at a time on a worker thread, so a slow API never blocks the executor. With `stream` on, the answer is
read as it is generated and each sentence goes to the TTS as soon as it is complete (SentenceSplitter; the first one of
a request cuts what the robot was saying, the rest have Say.append set and queue behind it).
Two models: `cloud` (base_url, the parameters above it) and `local` (local_url: the raw Latxa on the Orin's llama-server,
its own slot, temperature 0.2, the language hint). `backend` picks one and can be set live (demo `/llm cloud|local`); a session
keeps the model it started with."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import threading
import time

import rclpy
import rclpy.parameter
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from rcpt_common.floor_map import load_floor_map
from rcpt_msgs.msg import Intent, Say, Transcript
from rcpt_msgs.srv import Ask

from .client import ChatClient, load_api_key
from .session import MAX_SAY_CHARS, Reply, SentenceSplitter, Session

NOTHING_FOUND = 'Nothing found. Tell the visitor you do not know.'   # search_knowledge result without an answer


class ConversationNode(Node):
    def __init__(self):
        super().__init__('conversation')
        self.declare_parameter('map_file', '')
        self.declare_parameter('robot_name', 'Robot')
        self.declare_parameter('base_url', 'https://api.openai.com/v1')
        self.declare_parameter('model', 'gpt-6-luna')
        self.declare_parameter('api_key_env', 'CONVERSATION_API_KEY')
        self.declare_parameter('api_key_file', '')     # used when the variable is unset; never put the key in yaml
        self.declare_parameter('reasoning_effort', 'none')   # '' = not sent; gpt-6-luna takes tools only with 'none'
        self.declare_parameter('max_tokens', 300)
        self.declare_parameter('language_hint', False)  # tell the LLM the visitor's language tag: local models only
        self.declare_parameter('stream', True)          # speak each sentence as soon as it is generated
        self.declare_parameter('stream_min_chars', 30)  # shorter sentences wait for the next (each TTS call costs ~2 s)
        self.declare_parameter('stream_max_chars', 80)  # a longer open sentence is cut at its last comma (0 = never)
        self.declare_parameter('robot_gender', 'female')   # female | male | '': self-reference in the prompt (es)
        self.declare_parameter('temperature', -1.0)    # < 0 = not sent (the API's default); 0.2 for a local llama-server
        # llama-server slot to pin the conversation to (`id_slot`; < 0 = not sent, the cloud API): the Orin's one server
        # (scripts/orin.sh llm) gives the NLU slot 0 with its adapter, the conversation slot 1 without (no `lora` field =
        # the adapters at their load scale, 0 there: --lora-scaled FILE:0); a shared slot would lose its cache.
        self.declare_parameter('llama_slot', -1)
        # The local model, switched to with backend:=local (live: demo /llm local). '' = none.
        self.declare_parameter('backend', 'cloud')     # cloud | local
        self.declare_parameter('local_url', '')        # e.g. http://192.168.123.164:8080/v1 (scripts/orin.sh llm)
        self.declare_parameter('local_model', 'latxa')   # llama-server serves what it loaded whatever this says
        self.declare_parameter('local_slot', 1)
        self.declare_parameter('local_temperature', 0.2)
        self.declare_parameter('local_language_hint', True)
        self.declare_parameter('timeout_s', 15.0)
        self.declare_parameter('max_turns', 8)
        self.declare_parameter('idle_timeout_s', 20.0)
        self.declare_parameter('resume_s', 30.0)       # "take me there" right after the directions keeps the history
        self.declare_parameter('knowledge_timeout_s', 12.0)   # above knowledge.timeout_s
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        fm = load_floor_map(p('map_file'))
        self._places = {pid: fm.names.get(pid, {}) for pid in fm.places}
        self._aliases = {pid: [a for a, p in fm.aliases.items() if p == pid] for pid in fm.places}
        key = load_api_key(p('api_key_env'), p('api_key_file'))

        def options(temperature: float, slot: int) -> dict:
            out = {'max_completion_tokens': p('max_tokens')}
            if temperature >= 0:
                out['temperature'] = temperature
            if p('reasoning_effort'):
                out['reasoning_effort'] = p('reasoning_effort')
            if slot >= 0:
                out['id_slot'] = slot
            return out

        # name -> (client, usable, language_hint)
        self._backends = {'cloud': (ChatClient(p('base_url'), key, p('model'), options(p('temperature'), p('llama_slot'))),
                                    bool(key) or not p('base_url').startswith('https://api.openai.com'),
                                    p('language_hint'))}
        if p('local_url'):
            self._backends['local'] = (ChatClient(p('local_url'), '', p('local_model'),
                                                  options(p('local_temperature'), p('local_slot'))),
                                       True, p('local_language_hint'))
        if p('backend') not in self._backends:
            self.get_logger().error(f"backend {p('backend')!r} not available (local needs local_url): using cloud")
            self.set_parameters([rclpy.parameter.Parameter('backend', value='cloud')])
        self.add_on_set_parameters_callback(self._check_params)
        self._client = self._backends['cloud'][0]   # the current session's

        self._lock = threading.Lock()
        self._worker = ThreadPoolExecutor(max_workers=1)
        self._session: Session | None = None
        self._resumable: tuple[Session, float] | None = None   # session ended by a tool call, and when
        self._gen = 0                 # bumped on every start/end, so late results of an ended session are dropped
        self._last_activity = 0.0
        self._busy = False

        self._knowledge = self.create_client(Ask, 'knowledge/ask')
        self._say_pub = self.create_publisher(Say, 'dialogue/say', 10)
        self._intent_pub = self.create_publisher(Intent, 'nlu/intent_raw', 10)
        self._fallback_pub = self.create_publisher(Intent, 'conversation/fallback', 10)
        self._active_pub = self.create_publisher(Bool, 'conversation/active',
                                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._active_pub.publish(Bool(data=False))
        self.create_subscription(Intent, 'conversation/start', self._on_start, 10)
        self.create_subscription(Transcript, 'conversation/user_turn', self._on_turn, 10)
        self.create_timer(1.0, self._tick)
        cloud_ok = self._backends['cloud'][1]
        self.get_logger().info(f"conversation ready: cloud {p('model')} at {p('base_url')}"
                               f"{'' if cloud_ok else ' (NO API KEY: its hand-overs fall back)'}, local "
                               f"{p('local_url') or 'none'}; using {p('backend')}")

    def _check_params(self, params):
        for param in params:
            if param.name == 'backend' and param.value not in self._backends:
                return SetParametersResult(successful=False, reason=f'backend must be one of {sorted(self._backends)}'
                                           + ('' if 'local' in self._backends else ' (no local_url set)'))
        return SetParametersResult(successful=True)

    # -- events --------------------------------------------------------------------------------
    def _on_start(self, msg: Intent):
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        backend = p('backend')
        client, usable, language_hint = self._backends[backend]
        if not usable:
            return self._fallback_pub.publish(msg)
        with self._lock:
            if self._client is not client:
                self._resumable = None   # another model cannot continue the old one's history (other slot, prompt)
            self._client = client
            self._gen += 1
            gen, now = self._gen, time.monotonic()
            old, ended = self._resumable or (None, float('-inf'))
            resumed = old is not None and now - ended <= p('resume_s')
            if resumed:
                old.resume(msg.action, msg.raw_text, msg.language or old.lang, msg.destination)
                self._session = old
            else:
                self._session = Session(self._places, msg.action, msg.raw_text, msg.language or 'es',
                                        p('robot_name'), p('max_turns'), msg.destination, language_hint,
                                        p('robot_gender'), aliases=self._aliases)
            self._resumable, self._last_activity = None, now
        self._active_pub.publish(Bool(data=True))
        self.get_logger().info(f'conversation {"resumed" if resumed else "started"} ({backend}, {msg.action}, '
                               f'{msg.language}): '
                               f'{msg.raw_text!r}')
        self._worker.submit(self._ask, gen, msg, None)

    def _on_turn(self, msg: Transcript):
        with self._lock:
            gen, active = self._gen, self._session is not None
            self._last_activity = time.monotonic()
        if not active:   # ended while the NLU was forwarding: ask again with the fixed phrase
            return self._fallback_pub.publish(Intent(header=msg.header, action='unclear', language=msg.language,
                                                     raw_text=msg.text))
        self._worker.submit(self._ask, gen, Intent(header=msg.header, language=msg.language, raw_text=msg.text),
                            msg)

    def _tick(self):
        with self._lock:
            idle = (self._session is not None and not self._busy
                    and time.monotonic() - self._last_activity > self.get_parameter('idle_timeout_s').value)
        if idle:
            self._end('idle_timeout')

    # -- worker thread -------------------------------------------------------------------------
    def _ask(self, gen: int, start: Intent, turn: Transcript | None):
        with self._lock:
            session = self._session if gen == self._gen else None
            if session is None:
                return
            if turn is not None:
                session.add_turn(turn.text, turn.language)
                self.get_logger().info(f'visitor [{turn.language}]: {turn.text!r}')
            body = session.request()
            client = self._client
            self._busy = True
        t0 = time.monotonic()
        error = reply = None
        spoken = [0]   # sentences streamed to the TTS during this visitor turn
        while True:   # one request, plus one more after each search_knowledge
            streamed_before = spoken[0]
            try:
                message = self._request(client, body, gen, session, start, spoken, t0)
            except Exception as exc:   # network, timeout, HTTP error, malformed response
                error = exc
                break
            with self._lock:
                if gen != self._gen:
                    self._busy = False
                    return
                reply = session.on_message(message)
            if spoken[0] > streamed_before:   # its words were already said sentence by sentence
                reply.say_streamed = True
            if not reply.search:
                break
            if reply.say and not reply.say_streamed:   # "let me check" while searching
                self._act(Reply(reply.say), session, start, first=turn is None, append=spoken[0] > 0)
                spoken[0] += 1
            result = self._search(reply.search, session.lang)
            with self._lock:
                session.add_search_result(result)
                body = session.request()
        dt = time.monotonic() - t0
        with self._lock:
            self._busy = False
            self._last_activity = time.monotonic()
            if gen != self._gen:
                return
            first = turn is None
            lang = session.lang
            if error is not None:
                self.get_logger().error(f'conversation API failed after {dt:.1f}s: {error}')
        if error is not None:
            # First turn: the FSM's fixed phrase for the local label; later: ask to repeat (the NLU takes over again).
            self._end('api_error')
            fb = Intent(header=start.header, action=start.action if first else 'unclear',
                        language=start.language or lang, raw_text=start.raw_text)
            return self._fallback_pub.publish(fb)
        self.get_logger().info(f'llm ({dt:.1f}s): say={reply.say!r} action={reply.action or "-"} '
                               f'place={reply.place or "-"} end={reply.end or "-"}'
                               f'{" (streamed)" if reply.say_streamed else ""}')
        self._act(reply, session, start, first=turn is None, append=spoken[0] > 0)

    def _request(self, client: ChatClient, body: dict, gen: int, session: Session, start: Intent, spoken: list,
                 t0: float) -> dict:
        """One chat request; streamed, each complete sentence is published at once (unless the session ended)."""
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        if not p('stream'):
            return client.complete(body, p('timeout_s'))
        splitter, said = SentenceSplitter(p('stream_min_chars'), p('stream_max_chars')), [0]

        def speak(chunks):
            for text in chunks:
                if said[0] + len(text) > MAX_SAY_CHARS:
                    return
                with self._lock:
                    if gen != self._gen:
                        return
                said[0] += len(text)
                if spoken[0] == 0:
                    self.get_logger().info(f'first sentence after {time.monotonic() - t0:.2f}s')
                self._say(text, session.lang, start, append=spoken[0] > 0)
                spoken[0] += 1

        message = client.stream(body, p('timeout_s'), lambda piece: speak(splitter.feed(piece)))
        speak(splitter.flush())
        return message

    def _say(self, text: str, lang: str, start: Intent, append: bool):
        out = Say(text=text, language=lang, append=append)
        out.header.stamp = start.header.stamp
        self._say_pub.publish(out)

    def _act(self, reply: Reply, session: Session, start: Intent, first: bool, append: bool = False):
        if reply.say and not reply.say_streamed:
            self._say(reply.say, session.lang, start, append)
        if reply.end:
            self._end(reply.end, session if reply.end == 'tool' else None)
        if reply.end and not reply.say and not reply.action and reply.end not in ('abuse', 'done'):
            # Ended without a word: the fixed phrase (first turn: for the local label; later: ask to repeat).
            self._fallback_pub.publish(Intent(header=start.header, action=session.label if first else 'unclear',
                                              language=session.lang, raw_text=start.raw_text))
        if reply.action:
            out = Intent(header=start.header, action=reply.action, destination=reply.place, language=session.lang,
                         raw_text=start.raw_text, source='conversation')
            self._intent_pub.publish(out)

    def _search(self, query: str, lang: str) -> str:
        """knowledge/ask, from the worker thread (the executor completes the future); NOTHING_FOUND without an answer."""
        timeout_s = self.get_parameter('knowledge_timeout_s').value
        answer, why = '', 'knowledge/ask not available'
        if self._knowledge.wait_for_service(timeout_sec=0.5):
            future = self._knowledge.call_async(Ask.Request(question=query, language=lang))
            deadline = time.monotonic() + timeout_s
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            res = future.result() if future.done() else None
            answer, why = (res.answer, '') if res and res.success else ('', res.error if res else 'timeout')
        self.get_logger().info(f'search_knowledge {query!r}: {answer[:200]!r}' if answer else
                               f'search_knowledge {query!r}: nothing ({why})')
        return answer or NOTHING_FOUND

    def _end(self, reason: str, resumable: Session | None = None):
        with self._lock:
            if self._session is None:
                return
            self._session, self._gen = None, self._gen + 1
            self._resumable = (resumable, time.monotonic()) if resumable else None
        self._active_pub.publish(Bool(data=False))
        self.get_logger().info(f'conversation ended: {reason}')


def main(args=None):
    rclpy.init(args=args)
    node = ConversationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node._worker.shutdown(wait=False, cancel_futures=True)
    node.destroy_node()
    rclpy.try_shutdown()
