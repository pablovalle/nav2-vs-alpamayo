import json
import random
import sys
from pathlib import Path

import pytest

from rcpt_common.floor_map import load_floor_map
from rcpt_nlu import letters
from rcpt_nlu.backends import LlamaLettersBackend, map_places
from rcpt_nlu.schema import parse_intent_json

REPO = Path(__file__).resolve().parents[3]
MAP = REPO / 'src/rcpt_bringup/maps/example_floor.yaml'


def test_actions_and_grammar():
    assert list(letters.ACTIONS)[:2] == ['directions', 'escort'] and len(letters.ACTIONS) == 9
    d = letters.action_decision('hola', ['library'])
    assert letters.grammar(d) == 'root ::= ' + ' | '.join(f'"{c}"' for c in 'ABCDEFGHI')
    assert letters.key_of(d, 'C') == 'greeting'


def test_destination_only_shown_ids_plus_none():
    places = {'library': ['biblioteca', 'liburutegia'], '2.14': [], 'entrance': ['entrada']}
    d = letters.destination_decision('dónde está la biblioteca', places, ['2.14', 'biblioteca', 'library'])
    assert [(o['label'], o['key'], o['description']) for o in d['options']] == [
        ('A', 'library', 'biblioteca, liburutegia'), ('B', '2.14', '2.14'), ('C', 'none', 'no place in this list fits')]


def test_as_raw_drops_destination_unless_route():
    assert json.loads(letters.as_raw('escort', 'library')) == {'action': 'escort', 'destination': 'library'}
    assert json.loads(letters.as_raw('directions', 'none'))['destination'] == ''
    assert json.loads(letters.as_raw('question', 'library'))['destination'] == ''


def test_map_places_aliases_without_id():
    places = map_places(load_floor_map(MAP))
    assert places['library'] == ['biblioteca', 'liburutegia']
    assert places['2.14'][:2] == ['214', 'room 2.14']


def test_same_decisions_as_training_prompts():
    """The robot must ask exactly what finetune/tev1_prompts.py trained on (same eval place lists)."""
    if not (REPO / 'finetune/tev1_prompts.py').exists():
        pytest.skip('finetune/ not in this checkout')
    pytest.importorskip('yaml')
    sys.path.insert(0, str(REPO / 'finetune'))
    import prompts
    import tev1_prompts
    places = {pid: prompts.place_names(pid)[1:] for pid in prompts.POOL_IDS}
    rng = random.Random(0)
    for rec in rng.sample(prompts.load_jsonl(REPO / 'data/heldout.jsonl'), 30):
        names = prompts.eval_names(rec)
        assert letters.messages(letters.action_decision(rec['text'], names)) == \
            tev1_prompts.messages(tev1_prompts.action_decision(rec['text'], names))
        assert letters.messages(letters.destination_decision(rec['text'], places, names)) == \
            tev1_prompts.messages(tev1_prompts.destination_decision(rec['text'], names))
    assert letters.SYSTEM == tev1_prompts.SYSTEM and letters.ACTIONS == tev1_prompts.ACTIONS


class _FakeServer(LlamaLettersBackend):
    def __init__(self, answers, places=None):
        super().__init__('http://unused', places)
        self.answers, self.asked = list(answers), []

    def _choose(self, decision):
        self.asked.append(decision)
        return letters.key_of(decision, self.answers.pop(0))


def test_backend_two_decisions_for_routes():
    b = _FakeServer(['B', 'A'], {'library': ['biblioteca'], 'entrance': []})
    p = parse_intent_json(b.infer('llévame a la biblioteca', ['biblioteca', 'entrance', 'library']))
    assert p.valid and (p.action, p.destination) == ('escort', 'library') and len(b.asked) == 2


def test_backend_one_decision_otherwise():
    b = _FakeServer(['C'])
    p = parse_intent_json(b.infer('kaixo', ['library']))
    assert (p.action, p.destination) == ('greeting', '') and len(b.asked) == 1


def test_backend_without_places_uses_names():
    b = _FakeServer(['A', 'B'])
    assert json.loads(b.infer('where is the library', ['entrance', 'library']))['destination'] == 'library'
