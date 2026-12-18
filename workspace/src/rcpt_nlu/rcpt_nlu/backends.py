"""NLU backends: each maps (text, place names) to a raw JSON string."""
from __future__ import annotations

import json
import re
import urllib.error
import urllib.request

from rcpt_common.floor_map import normalize
from rcpt_common.semantic import contains, find_name, requested_action, route_hint

from . import cached_letters, generic_letters, letters
from .prompt import format_system
from .schema import INTENT_SCHEMA

_ESCORT = ('take me', 'bring me', 'escort', 'walk me', 'lead me', 'accompany', 'acompan', 'llevame', 'llévame',
           'lagundu')
_DIRECT = ('where', 'how do i get', 'how to get', 'directions', 'donde', 'dónde', 'como llego', 'cómo llego',
           'non', 'nola')
_INFO = ('schedule', 'timetable', 'open', 'hours', 'when', 'horario', 'cuando', 'cuándo', 'ordutegi', 'what', 'qué')
_HELLO = ('hello', 'hi ', 'hola', 'kaixo', 'good morning', 'buenos')
_BYE = ('thank', 'bye', 'see you', 'gracias', 'adios', 'hasta luego', 'eskerrik', 'mila esker', 'agur', 'gero arte')
_RUDE = ('stupid', 'idiot', 'shut up', 'useless', 'tonto', 'idiota', 'inutil', 'callate', 'ergel', 'txatar')


class RuleBackend:
    """Keyword baseline. Useful for tests and as the 'no SLM' point in comparisons."""

    def __init__(self, ambiguities=None):
        self.ambiguities = ambiguities or {}

    def system_prompt(self, place_names: list[str]) -> str:
        return ''

    def infer(self, text: str, place_names: list[str]) -> str:
        t = normalize(text)
        place = find_name(t, place_names)
        has = lambda words: any(contains(t, w) for w in words)  # noqa: E731
        escort = has(_ESCORT) or requested_action(t) == 'escort'
        hint = route_hint(text, place_names, self.ambiguities)
        if has(_RUDE):
            out = {'action': 'abuse', 'destination': '', 'query': ''}
        elif hint:
            out = {'action': hint[0], 'destination': hint[1], 'query': ''}
        elif place and escort:
            out = {'action': 'escort', 'destination': place, 'query': ''}
        elif place:
            out = {'action': 'directions', 'destination': place, 'query': ''}
        elif escort or has(_DIRECT):      # a route to somewhere not on the map
            out = {'action': 'unknown_place', 'destination': '', 'query': ''}
        elif has(_INFO) or '?' in t:
            out = {'action': 'question', 'destination': '', 'query': text.strip()}
        elif has(_HELLO):
            out = {'action': 'greeting', 'destination': '', 'query': ''}
        elif has(_BYE):
            out = {'action': 'remark', 'destination': '', 'query': ''}
        else:
            out = {'action': 'unclear', 'destination': '', 'query': ''}
        return json.dumps(out)


class LlamaServerBackend:
    """llama.cpp `llama-server` (OpenAI-compatible) with schema-constrained JSON output."""

    def __init__(self, url: str, timeout_s: float = 20.0):
        self._endpoint = url.rstrip('/') + '/v1/chat/completions'
        self._timeout = timeout_s

    def system_prompt(self, place_names: list[str]) -> str:
        return format_system(place_names)

    def infer(self, text: str, place_names: list[str]) -> str:
        body = {
            'messages': [
                {'role': 'system', 'content': format_system(place_names)},
                {'role': 'user', 'content': text},
            ],
            'temperature': 0,
            'max_tokens': 48,
            'chat_template_kwargs': {'enable_thinking': False},   # Gemma 4 / Qwen3 otherwise spend the budget thinking
            'response_format': {'type': 'json_object', 'schema': INTENT_SCHEMA},
        }
        req = urllib.request.Request(self._endpoint, json.dumps(body).encode(),
                                     {'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=self._timeout) as resp:
            return json.load(resp)['choices'][0]['message']['content']


class LlamaLettersBackend:
    """llama-server with an option-letter model (Tev1 format, letters.py): one grammar-constrained letter per
    decision, the action and then, for directions/escort, the destination. Returns the same JSON as the others.
    places: place id -> aliases (the map's, in order); without it every shown name is its own option."""

    def __init__(self, url: str, places: dict[str, list[str]] | None = None, timeout_s: float = 20.0):
        self._endpoint = url.rstrip('/') + '/v1/chat/completions'
        self._places = places
        self._timeout = timeout_s

    def system_prompt(self, place_names: list[str]) -> str:
        return letters.SYSTEM     # the options go in each decision (user message), not here

    def _choose(self, decision: dict) -> str:
        body = {
            'messages': letters.messages(decision),
            'temperature': 0,
            'max_tokens': 1,
            'chat_template_kwargs': {'enable_thinking': False},
            'grammar': letters.grammar(decision),
        }
        req = urllib.request.Request(self._endpoint, json.dumps(body).encode(),
                                     {'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=self._timeout) as resp:
            return letters.key_of(decision, json.load(resp)['choices'][0]['message']['content'])

    def infer(self, text: str, place_names: list[str]) -> str:
        action = self._choose(letters.action_decision(text, place_names))
        dest = ''
        if action in letters.ROUTE_ACTIONS:
            places = self._places if self._places is not None else {n: [] for n in place_names}
            dest = self._choose(letters.destination_decision(text, places, place_names))
        return letters.as_raw(action, dest)


class LlamaCachedBackend:
    """llama-server with a single-turn letter model (cached_letters.py): one /completion per utterance gives the
    action letter and, for directions/escort, the place letter. Qwen3.5 is a hybrid (recurrent) model, so
    llama-server cannot reuse a cached prefix once the prompt diverges: the fixed prefix is processed once and saved
    with the slot (needs llama-server --slot-save-path), and each utterance restores it first, so only the
    utterance is processed. Without --slot-save-path it still works, processing the whole prompt every time.
    Any other slot error fails that utterance and the next one tries again: falling back to whole prompts would time
    out every utterance (~42 s on CPU against timeout_s) while the server keeps working on the abandoned ones (a
    stuck demo on 2026-11-03). Slot actions on a busy slot wait for it (llama.cpp here), so processing the prefix
    always gets prefix_timeout_s.
    Every request asks for each adapter the server loaded at scale 1 (`lora`): one llama-server on the Orin serves this NLU
    (slot 0, adapter on) and the conversation (slot 1, adapter off), loading the adapter at scale 0 (--lora-scaled FILE:0).
    llama.cpp clears a slot's cache when its adapters change, so the two clients must stay on their own slots.
    places: place id -> aliases (the map's, in order); without it every shown name is its own place."""

    def __init__(self, url: str, places: dict[str, list[str]] | None = None, timeout_s: float = 20.0,
                 slot: int = 0, slot_file: str = 'rcpt_nlu_prefix.bin', prefix_timeout_s: float = 180.0):
        self._url = url.rstrip('/')
        self._places = places
        self._timeout = timeout_s
        self._prefix_timeout = prefix_timeout_s
        self._slot = slot
        self._file = slot_file
        self._saved = None        # the prefix in slot_file, written by this backend
        self._slots = True        # False once the server said it cannot save slots (no --slot-save-path)
        self._lora = None         # the `lora` field, from the server's adapters (asked once); [] = none, not sent

    def _get(self, path: str) -> object:
        with urllib.request.urlopen(self._url + path, timeout=self._timeout) as resp:
            return json.load(resp)

    def _post(self, path: str, body: dict, timeout: float | None = None) -> dict:
        req = urllib.request.Request(self._url + path, json.dumps(body).encode(), {'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=timeout or self._timeout) as resp:
            return json.load(resp)

    def _complete(self, body: dict, timeout: float | None = None) -> dict:
        """/completion on this backend's slot with every loaded adapter at scale 1. An unreachable server raises (that
        utterance fails, the next asks again); one without the endpoint gets no `lora` field."""
        if self._lora is None:
            try:
                self._lora = [{'id': a['id'], 'scale': 1.0} for a in self._get('/lora-adapters')]
            except urllib.error.HTTPError:
                self._lora = []
        extra = {'lora': self._lora} if self._lora else {}
        return self._post('/completion', {**body, **extra, 'id_slot': self._slot, 'cache_prompt': True}, timeout)

    def _load_prefix(self, prefix: str) -> None:
        if not self._slots:
            return
        if prefix == self._saved:
            try:
                self._post(f'/slots/{self._slot}?action=restore', {'filename': self._file})
                return
            except urllib.error.HTTPError as e:
                self._saved = None
                if e.code >= 500:             # server trouble: try again with the next utterance
                    raise
                # else e.g. the server restarted with another --slot-save-path: process the prefix again
        try:
            self._complete({'prompt': prefix, 'n_predict': 0}, self._prefix_timeout)
            self._post(f'/slots/{self._slot}?action=save', {'filename': self._file})
            self._saved = prefix
        except urllib.error.HTTPError as e:
            if e.code != 501:                 # 501 = no --slot-save-path (checked): whole prompts from now on
                raise
            self._slots = False

    def _shown(self, place_names: list[str]):
        return cached_letters.shown(self._places if self._places is not None else {n: [] for n in place_names},
                                    place_names)

    def system_prompt(self, place_names: list[str]) -> str:
        return cached_letters.system(self._shown(place_names))

    def warm(self, place_names: list[str], timeout_s: float = 180.0) -> None:
        """Process and save the prefix now: the first time takes far longer than one utterance (~42 s on CPU)."""
        timeout, self._prefix_timeout = self._prefix_timeout, timeout_s
        try:
            self._load_prefix(cached_letters.prefix(self._shown(place_names)))
        finally:
            self._prefix_timeout = timeout

    def infer(self, text: str, place_names: list[str]) -> str:
        places = self._shown(place_names)
        self._load_prefix(cached_letters.prefix(places))
        out = self._complete({
            'prompt': cached_letters.prompt(text, places),
            'n_predict': 3,
            'temperature': 0,
            'grammar': cached_letters.grammar(places),
        })
        return cached_letters.as_raw(*cached_letters.parse(out['content'], places))


class LlamaGenericBackend(LlamaCachedBackend):
    """LlamaCachedBackend for the generic three-line format (generic_letters.py, campus + supermarket): the same
    saved-prefix mechanism, but the answer is action, place and item, so the raw JSON carries `item` too (not read by
    the rest of the pipeline yet; the safety gate does not check it either)."""

    def _shown(self, place_names: list[str]):
        return generic_letters.shown(self._places if self._places is not None else {n: [] for n in place_names},
                                     place_names)

    def system_prompt(self, place_names: list[str]) -> str:
        return generic_letters.system(self._shown(place_names))

    def warm(self, place_names: list[str], timeout_s: float = 180.0) -> None:
        timeout, self._prefix_timeout = self._prefix_timeout, timeout_s
        try:
            self._load_prefix(generic_letters.prefix(self._shown(place_names)))
        finally:
            self._prefix_timeout = timeout

    def infer(self, text: str, place_names: list[str]) -> str:
        return generic_letters.as_raw(*self.infer_parsed(text, place_names))

    def infer_parsed(self, text: str, place_names: list[str]) -> tuple[str, str, str]:
        """(action, place id or '', item or '')."""
        places = self._shown(place_names)
        self._load_prefix(generic_letters.prefix(places))
        out = self._complete({
            'prompt': generic_letters.prompt(text, places),
            'n_predict': 48,
            'temperature': 0,
            'grammar': generic_letters.grammar(places),
        })
        return generic_letters.parse(out['content'], places)


def map_places(fm) -> dict[str, list[str]]:
    """Place id -> its normalized aliases (not the id itself), from a FloorMap."""
    return {pid: [a for a, p in fm.aliases.items() if p == pid and a != normalize(pid)] for pid in fm.places}


def make_backend(name: str, llama_url: str, places: dict[str, list[str]] | None = None, ambiguities=None):
    if name == 'rule':
        return RuleBackend(ambiguities)
    if name == 'llama_server':
        return LlamaServerBackend(llama_url)
    if name == 'llama_letters':
        return LlamaLettersBackend(llama_url, places)
    if name == 'llama_cached':
        return LlamaCachedBackend(llama_url, places)
    if name == 'llama_generic':
        return LlamaGenericBackend(llama_url, places)
    raise ValueError(f'unknown nlu backend {name!r} (use rule | llama_server | llama_letters | llama_cached | llama_generic)')
