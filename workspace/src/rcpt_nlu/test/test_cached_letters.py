import io
import json
import sys
import urllib.error
from pathlib import Path

import pytest

from rcpt_nlu import cached_letters as cl
from rcpt_nlu.backends import LlamaCachedBackend, make_backend
from rcpt_nlu.schema import parse_intent_json

REPO = Path(__file__).resolve().parents[3]
PLACES = {'library': ['biblioteca', 'liburutegia'], '2.14': [], 'entrance': ['entrada']}


def test_system_lists_actions_and_places():
    s = cl.system(PLACES)
    assert 'A directions: ' in s and 'I unclear: ' in s and 'not among the known places' in s
    assert s.endswith('Known places:\na library: biblioteca, liburutegia\nb 2.14\nc entrance: entrada')


def test_prefix_is_a_prefix_ending_in_newline():
    p = cl.prompt('  where is the library ', PLACES)
    assert p.startswith(cl.prefix(PLACES)) and cl.prefix(PLACES).endswith('\n')
    assert p[len(cl.prefix(PLACES)):].startswith('"where is the library"<|im_end|>')
    assert p.endswith('<|im_start|>assistant\n<think>\n\n</think>\n\n')


def test_shown_keeps_map_order_and_limits():
    assert list(cl.shown(PLACES, ['entrance', 'biblioteca', 'library', '2.14'])) == ['library', '2.14', 'entrance']
    with pytest.raises(ValueError):
        cl.shown(PLACES, ['gym'])
    with pytest.raises(ValueError):
        cl.shown({str(i): [] for i in range(27)}, [str(i) for i in range(27)])


def test_grammar_and_answers():
    assert cl.grammar(PLACES) == 'root ::= [AB] "\\n" [a-c] | [C-I]'
    assert cl.answer('escort', 'entrance', PLACES) == 'B\nc'
    assert cl.answer('greeting', '', PLACES) == 'C'
    assert cl.parse('B\nc', PLACES) == ('escort', 'entrance')
    assert cl.parse('F', PLACES) == ('unknown_place', '')
    for action in cl.ACTIONS:
        dest = 'library' if action in cl.ROUTE_ACTIONS else ''
        assert cl.parse(cl.answer(action, dest, PLACES), PLACES) == (action, dest)


def test_finetune_loads_the_same_file():
    if not (REPO / 'finetune/prompts.py').exists():
        pytest.skip('finetune/ not in this checkout')
    pytest.importorskip('yaml')
    sys.path.insert(0, str(REPO / 'finetune'))
    import prompts
    assert Path(prompts.cached_letters.__file__).resolve() == Path(cl.__file__).resolve()


class _FakeServer(LlamaCachedBackend):
    def __init__(self, answers, can_save=True, errors=None):
        super().__init__('http://unused', PLACES)
        self.answers, self.calls, self.can_save = list(answers), [], can_save
        self.errors = dict(errors or {})   # path -> HTTP codes to raise, one per call
        self.timeouts, self.bodies = [], []
        self.adapters = [{'id': 0, 'path': 'x.gguf', 'scale': 0.0}]   # loaded with --lora-scaled FILE:0

    def _get(self, path):
        assert path == '/lora-adapters'
        return self.adapters

    def _post(self, path, body, timeout=None):
        self.calls.append(path)
        self.bodies.append(body)
        self.timeouts.append(timeout or self._timeout)
        if '/slots/' in path and not self.can_save:
            raise urllib.error.HTTPError(path, 501, 'no --slot-save-path', {}, io.BytesIO())
        if self.errors.get(path):
            raise urllib.error.HTTPError(path, self.errors[path].pop(0), 'error', {}, io.BytesIO())
        return {'content': self.answers.pop(0)} if path == '/completion' and body['n_predict'] else {}


def test_backend_saves_once_then_restores():
    b = _FakeServer(['A\na', 'G'])
    names = ['library', 'biblioteca', '2.14', 'entrance']
    assert json.loads(b.infer('where is the library', names)) == {'action': 'directions', 'destination': 'library'}
    p = parse_intent_json(b.infer('what time is it', names))
    assert (p.action, p.destination) == ('question', '')
    assert b.calls == ['/completion', '/slots/0?action=save', '/completion', '/slots/0?action=restore', '/completion']


def test_warm_saves_the_prefix_for_the_first_utterance():
    b = _FakeServer(['A\na'])
    names = ['library', 'entrance']
    b.warm(names)
    assert b.calls == ['/completion', '/slots/0?action=save'] and b._timeout == 20.0
    b.infer('where is the library', names)
    assert b.calls[2:] == ['/slots/0?action=restore', '/completion']


def test_backend_saves_again_when_places_change():
    b = _FakeServer(['C', 'C'])
    b.infer('hola', ['library'])
    b.infer('hola', ['library', 'entrance'])
    assert b.calls.count('/slots/0?action=save') == 2 and '/slots/0?action=restore' not in b.calls


def test_backend_without_slot_saving_still_answers():
    b = _FakeServer(['B\na', 'D'], can_save=False)
    assert json.loads(b.infer('take me to the entrance', ['entrance']))['destination'] == 'entrance'
    b.infer('thanks', ['entrance'])
    assert b.calls.count('/slots/0?action=save') == 1     # tried once, then whole prompts only



def test_busy_slot_fails_the_utterance_and_the_next_one_retries():
    # A failed save used to switch caching off for good: every utterance then processed the whole prompt and timed out.
    b = _FakeServer(['A\na'], errors={'/slots/0?action=save': [503]})
    with pytest.raises(urllib.error.HTTPError):
        b.warm(['library'])
    assert b._slots
    assert json.loads(b.infer('where is the library', ['library']))['destination'] == 'library'
    assert b.calls[2:] == ['/completion', '/slots/0?action=save', '/completion']


def test_busy_slot_on_restore_fails_fast_then_recovers():
    b = _FakeServer(['A\na', 'A\na'], errors={'/slots/0?action=restore': [503]})
    b.warm(['library'])
    with pytest.raises(urllib.error.HTTPError):
        b.infer('where is the library', ['library'])
    b.infer('where is the library', ['library'])
    assert b.calls[3:] == ['/completion', '/slots/0?action=save', '/completion']


def test_prefix_gets_the_long_timeout():
    b = _FakeServer(['G'])
    b.infer('what time is it', ['library'])
    assert b.timeouts == [180.0, 20.0, 20.0]


def test_completions_ask_for_the_adapter_on_their_own_slot():
    b = _FakeServer(['A\na'])
    b.infer('where is the library', ['library'])
    done = [x for p, x in zip(b.calls, b.bodies) if p == '/completion']
    assert len(done) == 2 and all(x['lora'] == [{'id': 0, 'scale': 1.0}] and x['id_slot'] == 0 for x in done)


def test_no_lora_field_without_adapters():
    b = _FakeServer(['A\na'])
    b.adapters = []
    b.infer('where is the library', ['library'])
    assert not any('lora' in x for x in b.bodies)


def test_make_backend():
    assert isinstance(make_backend('llama_cached', 'http://x', PLACES), LlamaCachedBackend)
    assert type(make_backend('llama_generic', 'http://x', PLACES)).__name__ == 'LlamaGenericBackend'
