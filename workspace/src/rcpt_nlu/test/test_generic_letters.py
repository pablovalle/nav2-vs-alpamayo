import json
import sys
from pathlib import Path

import pytest

from rcpt_nlu import generic_letters as gl

REPO = Path(__file__).resolve().parents[3]
PLACES = {'library': ['biblioteca'], 'bakery': [], 'fresh-produce-section': ['frutería']}
TOKENIZER = Path.home() / '.local/share/models/hf/Latxa-Qwen3.5-4B/tokenizer.json'


def test_system_has_instruction_actions_and_places():
    s = gl.system(PLACES)
    assert s.startswith('You are the natural-language understanding layer of a guide robot')
    assert 'A directions: ' in s and 'I unclear: ' in s
    assert s.endswith('Known places:\na library: biblioteca\nb bakery\nc fresh-produce-section: frutería')


def test_prefix_is_a_prefix_ending_in_newline():
    p = gl.prompt(' where are the bananas ', PLACES)
    assert p.startswith(gl.prefix(PLACES)) and gl.prefix(PLACES).endswith('\n')
    assert p[len(gl.prefix(PLACES)):].startswith('"where are the bananas"<|im_end|>')


@pytest.mark.parametrize('action, dest, item, out', [
    ('directions', 'library', '', 'A\na\n-'),
    ('directions', 'fresh-produce-section', 'bananas', 'A\nc\nbananas'),
    ('escort', 'bakery', 'pan de molde', 'B\nb\npan de molde'),
    ('unknown_place', '', 'pharmacy', 'F\n-\npharmacy'),
    ('greeting', '', '', 'C\n-\n-'),
    ('unclear', '', '', 'I\n-\n-'),
])
def test_answer_parse_roundtrip(action, dest, item, out):
    assert gl.answer(action, dest, item, PLACES) == out
    assert gl.parse(out, PLACES) == (action, dest, item)


def test_parse_ignores_item_of_other_actions_and_trailing_newline():
    assert gl.parse('C\n-\n-\n', PLACES) == ('greeting', '', '')


def test_parse_rejects_unknown_letters():
    with pytest.raises(ValueError):
        gl.parse('Z\n-\n-', PLACES)
    with pytest.raises(ValueError):
        gl.parse('A\nz\n-', PLACES)


def test_many_places_use_the_whole_alphabet():
    many = {f'p{i}': [] for i in range(62)}
    assert gl.shown(many, list(many)) == many
    assert gl.answer('directions', 'p61', '', many) == 'A\n9\n-'
    assert gl.parse('A\n9\n-', many) == ('directions', 'p61', '')
    with pytest.raises(ValueError):
        gl.system({f'p{i}': [] for i in range(63)})


def test_grammar_ranges():
    g = gl.grammar(PLACES)
    assert 'root ::= [AB] "\\n" place "\\n" item | "F\\n-\\n" item | [CDEGHI] "\\n-\\n-"' in g
    assert 'place ::= [a-c]' in g
    assert gl.grammar({f'p{i}': [] for i in range(40)}).count('place ::= [a-zA-N]') == 1


def test_as_raw_blanks_destination_of_other_actions():
    assert json.loads(gl.as_raw('greeting', 'library', '')) == {'action': 'greeting', 'destination': '', 'item': ''}


@pytest.mark.skipif(not TOKENIZER.exists(), reason='Latxa-Qwen3.5 tokenizer not downloaded')
def test_every_answer_has_one_tokenization():
    """Each answer line boundary is its own token, for every place char and item start, so the tokens the model
    generates one by one are exactly the tokens the training text is encoded to."""
    tokenizers = pytest.importorskip('tokenizers')
    tok = tokenizers.Tokenizer.from_file(str(TOKENIZER))
    nl = tok.encode('\n').ids
    assert len(nl) == 1
    for c in gl.PLACE_LETTERS + gl.NONE:
        cid = tok.encode(c).ids
        assert len(cid) == 1, c
        for act in 'ABF':
            for item in ('bananas', 'platanoak', '2 kilos', '-', '"leche"', '(a)', '#1', 'ñoquis'):
                lead = tok.encode(act).ids + nl + cid + nl
                assert tok.encode(f'{act}\n{c}\n{item}').ids[:len(lead)] == lead, (c, act, item)
    assert tok.encode('C\n-\n-').tokens == ['C', 'Ċ', '-', 'Ċ', '-']
