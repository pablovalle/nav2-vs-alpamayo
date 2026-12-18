"""One conversation with the LLM. Pure logic, no ROS or network: the node sends `request()` to an OpenAI-compatible
chat API and feeds the returned message to `on_message()`.

The LLM never moves the robot: it acts only through tools, whose `place` is an enum of the map's place ids, and each
tool call becomes an ordinary intent that goes through the safety node and the dialogue FSM. A tool call ends the
session (the FSM speaks the directions or starts the guide), as does end_conversation, max_turns or an empty answer.
A session ended by a tool call can be resumed by the next hand-over ("take me there" after the directions), so the
LLM still knows what "there" is. search_knowledge does not end the turn: the node runs the search (rcpt_knowledge's
`knowledge/ask`), hands the result back with add_search_result() and asks again. Handed over during a guide
(`guide` = its place), the LLM can also call stop / resume, which become the same intents as the fixed commands.
SentenceSplitter cuts a streamed answer into sentences for the TTS as they arrive (the node's `stream` mode).
confirm_place(place, then) becomes confirm_directions / confirm_escort: the dialogue asks the fixed "Do you mean
{place}?" and acts only on the visitor's fixed yes. An escort call to a place the visitor never named (none of its
names or aliases in anything they said this session, `grounded`) is turned into confirm_escort the same way, so a
talkative LLM cannot walk someone to a room only it mentioned (docs/conversation_backend.md, Grounding). Directions
are not checked: saying a route moves nobody.
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass, field

from rcpt_common.floor_map import normalize

LANGUAGE_NAMES = {'es': 'Spanish', 'eu': 'Basque', 'en': 'English'}
MAX_SAY_CHARS = 300
MAX_SEARCHES = 2       # per visitor turn; one more call ends the session (bad_tool)


@dataclass
class Reply:
    say: str = ''          # what the robot says now ('' = nothing)
    action: str = ''       # directions | escort | confirm_directions | confirm_escort | stop | resume: an intent for the
    #                        safety node, '' otherwise
    place: str = ''
    end: str = ''          # why the session ended ('' = it goes on): tool | done | abuse | off_topic | max_turns | empty | bad_tool
    search: str = ''       # search_knowledge query: run it, add_search_result(), request again
    say_streamed: bool = False   # `say` was already sent to the TTS sentence by sentence (the node's stream mode)


@dataclass
class Session:
    places: dict[str, dict[str, str]]   # place id -> spoken names per language (the map's `names`)
    label: str                          # the local label that started it
    text: str
    lang: str
    robot_name: str = 'Robot'
    max_turns: int = 8
    guide: str = ''        # place the robot is escorting the visitor to, '' when it is not
    language_hint: bool = False   # name the visitor's language (from ASR / the demo) in the prompt: for a local model
    gender: str = 'female'        # female | male | '' (not said): how the robot refers to itself (Spanish agreement)
    aliases: dict[str, list[str]] = field(default_factory=dict)   # place id -> what a visitor may call it (the map's
    #                                                               aliases): escort without confirming only to these
    turns: int = 0
    messages: list[dict] = field(default_factory=list)
    searches: int = 0      # this turn
    _pending: str = ''     # id of the search_knowledge call awaiting its result

    def __post_init__(self):
        self.messages = [{'role': 'system', 'content': self.system_prompt()}, self._user(self.text)]
        self.turns = 1

    def system_prompt(self) -> str:
        places = '\n'.join(f'- {pid}: ' + ', '.join(f'{lang} "{name}"' for lang, name in names.items()
                                                    if lang in LANGUAGE_NAMES)
                           for pid, names in self.places.items())
        return (
            f'You are {self.robot_name}, a receptionist robot standing on one floor of a university building. '
            'Visitors talk to you; your words are spoken aloud by text-to-speech.' + self._gender_note()
            + self._wake_note() + '\n'
            'Rules:\n'
            '- Answer in the language of the visitor\'s last message (Spanish, Basque or English). '
            'At most two short sentences, plain text: no lists, markdown, emoji or URLs.\n'
            '- The only things you can do are the tools: give_directions and escort to the places below, and '
            'end_conversation. Never claim to have done anything else (opening doors, booking rooms, calling someone).\n'
            '- Call give_directions or escort only for a place the visitor asked for or clearly agreed to; if you are '
            'not sure which place they mean, ask. Do not say the directions yourself: the tool does it. When you '
            'think they mean a place they did not name (they described it, or you suggested it), call confirm_place: '
            'the robot asks them "do you mean ...?" and acts on their yes.\n'
            '- Never mention a place that is not in the list as if it were on this floor. If they want something that is '
            'not here, say you do not know where it is.\n'
            '- For any question about the university (services, timetables, people, procedures, events), call '
            'search_knowledge with a short query first and answer from its result; if it finds nothing, say you do '
            'not know.\n'
            '- Politely refuse anything a receptionist robot must not do (restricted areas, private data, harming '
            'anyone). If the visitor is insulting or abusive, call end_conversation with reason "abuse" and say '
            '"". When they are done (thanks, bye), call end_conversation with reason "done" and a short goodbye in '
            'say. Only end with "off_topic" after telling them, in say, what you can help with.\n'
            f'Places on this floor (id: names):\n{places}\n'
            f'The local model labelled the visitor\'s first message as "{self.label}" (a hint, may be wrong).'
            + self._guide_note() + self._language_note()
        )

    def _wake_note(self) -> str:
        if self.robot_name.lower() == 'robot':
            return ''
        examples = ' (e.g. "y ziar", "izcia", "itzia")' if self.robot_name.lower() == 'itziar' else ''
        return (f' Visitors start talking to you with your name or the word "robot"; speech recognition often '
                f'misspells your name{examples}, so read such words as your name.')

    def _gender_note(self) -> str:
        if self.gender == 'female':
            return (' You speak with a woman\'s voice and refer to yourself in the feminine: in Spanish "soy una robot", '
                    '"encantada", "estoy lista" (Basque has no grammatical gender).')
        if self.gender == 'male':
            return (' You speak with a man\'s voice and refer to yourself in the masculine: in Spanish "soy un robot", '
                    '"encantado", "estoy listo".')
        return ''

    def _language_note(self) -> str:
        # Last in the prompt, refreshed when the visitor's language changes: without it Latxa-Qwen3.5-4B answered
        # refusals and "I don't know" in English (8 of 21 replies, eval/conversation_bench.py; 0 with it). Off for the
        # cloud model, which tells the language from the words better than the tag does (typed input is tagged 'en').
        if not self.language_hint:
            return ''
        name = LANGUAGE_NAMES.get(self.lang, 'Spanish')
        return f'\nThe visitor speaks {name}: everything you say must be in {name}.'

    def _guide_note(self) -> str:
        if not self.guide:
            return ''
        names = self.places.get(self.guide, {})
        name = names.get(self.lang) or names.get('en') or self.guide
        return (f'\nRight now you are escorting the visitor to {self.guide} ({name}): walking, or stopped on the way. '
                'Speech recognition often garbles short commands, so their message may be a misheard "stop"/"wait" '
                '(Spanish "para", "espera"; Basque "gelditu", "itxaron") or "go on" ("sigue", "jarraitu"). If they want '
                'you to stop or wait, call stop; if they want to go on, call resume (the robot says its own words for '
                'both). Do not call escort to the same place again.')

    def tools(self) -> list[dict]:
        place = {'type': 'string', 'enum': list(self.places), 'description': 'place id from the list'}

        def tool(name: str, description: str, props: dict) -> dict:
            return {'type': 'function', 'function': {
                'name': name, 'description': description,
                'parameters': {'type': 'object', 'properties': props, 'required': list(props),
                               'additionalProperties': False}}}

        return [
            tool('give_directions', 'Tell the visitor the way to a place on this floor (the robot speaks the route).',
                 {'place': place}),
            tool('escort', 'Walk with the visitor to a place on this floor.', {'place': place}),
            tool('confirm_place', 'Ask the visitor whether they mean this place (the robot asks "do you mean ...?" '
                 'and waits for yes or no), then give directions or walk there on their yes.',
                 {'place': place, 'then': {'type': 'string', 'enum': ['directions', 'escort']}}),
            tool('search_knowledge', 'Search the university knowledge base (services, timetables, people, '
                 'procedures, events). Returns the relevant passages.',
                 {'query': {'type': 'string', 'description': "what to look for, in the visitor's language"}}),
            tool('stop', 'Stop walking now (only while escorting the visitor).', {}),
            tool('resume', 'Go on walking to the place you were escorting the visitor to.', {}),
            tool('end_conversation', 'End the conversation.',
                 {'reason': {'type': 'string', 'enum': ['done', 'abuse', 'off_topic']},
                  'say': {'type': 'string', 'description': 'last words to the visitor, in their language; '
                                                           '"" for abuse'}}),
        ]

    def request(self) -> dict:
        """Chat-completions body without `model` and sampling options (the node adds them)."""
        return {'messages': self.messages, 'tools': self.tools()}

    def resume(self, label: str, text: str, lang: str, guide: str = '') -> None:
        """A new hand-over shortly after this session ended: go on with the same history."""
        self.label, self.turns, self.guide = label, 0, guide
        self.messages[0] = {'role': 'system', 'content': self.system_prompt()}
        self.add_turn(text, lang)

    def add_turn(self, text: str, lang: str) -> None:
        self.messages.append(self._user(text))
        if lang and lang != self.lang:
            self.lang = lang
            self.messages[0] = {'role': 'system', 'content': self.system_prompt()}
        self.turns += 1
        self.searches = 0

    def add_search_result(self, text: str) -> None:
        self.messages.append({'role': 'tool', 'tool_call_id': self._pending, 'content': text})
        self._pending = ''

    def on_message(self, message: dict) -> Reply:
        """The assistant message of a chat-completions response -> what to do."""
        say = clean_speech(message.get('content') or '')
        calls = message.get('tool_calls') or []
        if calls:
            call = calls[0]
            fn = call.get('function', {})
            name, args = fn.get('name', ''), _json(fn.get('arguments'))
            if name == 'search_knowledge' and str(args.get('query') or '').strip() and self.searches < MAX_SEARCHES:
                self.searches += 1
                self._pending = call.get('id', '')
                self.messages.append({'role': 'assistant', 'content': say or None, 'tool_calls': [call]})
                return Reply(say, search=str(args['query']).strip())
            if name in ('give_directions', 'escort') and args.get('place') in self.places:
                reply = Reply(say, 'directions' if name == 'give_directions' else 'escort', args['place'], 'tool')
                if name == 'escort' and not self.grounded(args['place']):
                    reply = Reply('', 'confirm_escort', args['place'], 'tool')   # the robot asks; its words go
            elif name == 'confirm_place' and args.get('place') in self.places:
                then = 'escort' if args.get('then') == 'escort' else 'directions'
                reply = Reply('', f'confirm_{then}', args['place'], 'tool')
            elif name in ('stop', 'resume'):
                reply = Reply('', name, end='tool')   # the FSM says "stopped" / goes on: no second sentence
            elif name == 'end_conversation':
                reason = args.get('reason') if args.get('reason') in ('done', 'abuse', 'off_topic') else 'done'
                last = say or clean_speech(str(args.get('say') or ''))
                reply = Reply('' if reason == 'abuse' else last, end=reason)
            else:
                return Reply(end='bad_tool')
            # Kept (with its result, as the API requires) so that a resumed session knows what was done.
            self.messages.append({'role': 'assistant', 'content': say or None, 'tool_calls': [call]})
            self.messages.append({'role': 'tool', 'tool_call_id': call.get('id', ''),
                                  'content': 'done' if reply.action else 'conversation ended'})
            return reply
        if not say:
            return Reply(end='empty')
        self.messages.append({'role': 'assistant', 'content': say})
        return Reply(say, end='max_turns' if self.turns >= self.max_turns else '')

    def grounded(self, place: str) -> bool:
        """The visitor named the place: its id, one of its aliases or one of its spoken names occurs (normalised, from
        a word start, with up to 6 more letters for Basque endings: "liburutegira", "2.14ra") in something they said
        this session."""
        names = {place, *self.aliases.get(place, []),
                 *(v for k,v in self.places.get(place, {}).items() if k in LANGUAGE_NAMES)}
        said = ' '.join(re.findall(r'[\w.]+', normalize(' '.join(
            m['content'] for m in self.messages if m['role'] == 'user' and isinstance(m['content'], str)))))
        for name in names:
            words = ' '.join(re.findall(r'[\w.]+', normalize(name)))
            if words and re.search(rf'(?<![\w.]){re.escape(words)}[^\W\d_]{{0,6}}(?![\w])', said):
                return True
        return False

    def _user(self, text: str) -> dict:
        return {'role': 'user', 'content': text}


def clean_speech(text: str) -> str:
    """Plain text for TTS: no markdown or line breaks, at most MAX_SAY_CHARS (cut at a sentence end if possible)."""
    text = re.sub(r'[*_#`>]+', '', text)
    text = re.sub(r'^\s*[-•]\s*', '', text, flags=re.M)
    text = ' '.join(text.split())
    if len(text) <= MAX_SAY_CHARS:
        return text
    cut = text[:MAX_SAY_CHARS]
    end = max(cut.rfind(c) for c in '.!?')
    return cut[:end + 1] if end > 0 else cut.rsplit(' ', 1)[0] + '…'


def _json(raw) -> dict:
    if isinstance(raw, dict):
        return raw
    try:
        out = json.loads(raw or '{}')
    except ValueError:
        return {}
    return out if isinstance(out, dict) else {}


class SentenceSplitter:
    """Streamed text -> speakable chunks as soon as each is complete. A chunk ends at . ! ? or … followed by a space
    (so "9.00" or "2.14" never split); chunks shorter than `min_chars` wait for the next sentence, because every TTS
    call pays a fixed cost (aHoTTS loads its voice: ~2 s) and "¡Hola!" alone would leave a gap after it."""

    _END = re.compile(r'[.!?…]+["\')»*_]*\s')
    _PAUSE = re.compile(r'[,;:]\s')

    def __init__(self, min_chars: int = 30, max_chars: int = 80):
        self.min_chars, self.max_chars, self.buf = min_chars, max_chars, ''

    def feed(self, text: str) -> list[str]:
        """Complete chunks so far. A sentence still open past max_chars is cut after its last comma/semicolon/colon
        (beyond min_chars): one long sentence would otherwise hold back the first audio until it ends."""
        self.buf += text
        out, start = [], 0
        for m in self._END.finditer(self.buf):
            if m.end() - start >= self.min_chars:
                out.append(self.buf[start:m.end()])
                start = m.end()
        if self.max_chars and len(self.buf) - start > self.max_chars:
            cuts = [m.end() for m in self._PAUSE.finditer(self.buf, start) if m.end() - start >= self.min_chars]
            if cuts:
                out.append(self.buf[start:cuts[-1]])
                start = cuts[-1]
        self.buf = self.buf[start:]
        return [c for c in (clean_speech(x) for x in out) if c]

    def flush(self) -> list[str]:
        rest, self.buf = clean_speech(self.buf), ''
        return [rest] if rest else []
