import random
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
if not (REPO / 'finetune/generic_data.py').exists():
    pytest.skip('finetune/ not in this checkout', allow_module_level=True)
pytest.importorskip('yaml')
sys.path.insert(0, str(REPO / 'finetune'))
import generic_data as gd  # noqa: E402
from rcpt_nlu import generic_letters as gl  # noqa: E402


def test_finetune_loads_the_same_generic_letters_file():
    assert Path(gd.gl.__file__).resolve() == Path(gl.__file__).resolve()


def test_pools_fit_the_alphabet_and_keep_aliases_normalised():
    assert len(gd.POOLS['campus']) == 13 and len(gd.POOLS['supermarket']) == 34
    assert gd.POOLS['supermarket']['customer-service'][0] == 'atencion al cliente'


def test_load_tags_domains_and_every_destination_is_in_its_pool():
    for split, n in (('train', 2432 + 1618), ('heldout', 300 + 263)):
        recs = gd.load(REPO / 'data', split)
        assert len(recs) == n and {r['domain'] for r in recs} == {'campus', 'supermarket'}
        for r in recs:
            assert 'item' in r
            if r['action'] in gl.ROUTE_ACTIONS:
                assert r['destination'] in gd.POOLS[r['domain']], r


def test_places_for_always_contains_the_target_in_pool_order():
    rng = random.Random(0)
    for r in gd.load(REPO / 'data', 'train')[::7]:
        places = gd.places_for(r, rng)
        pool = list(gd.POOLS[r['domain']])
        assert list(places) == [p for p in pool if p in places]
        assert 5 <= len(places) <= len(pool) and (not r['destination'] or r['destination'] in places)


def test_eval_places_are_deterministic():
    r = gd.load(REPO / 'data', 'heldout')[0]
    assert gd.eval_places(r) == gd.eval_places(r)


def test_every_record_has_a_trainable_answer():
    rng = random.Random(1)
    for r in gd.load(REPO / 'data', 'train'):
        places = gd.places_for(r, rng)
        out = gd.target(r, places)
        assert gl.parse(out, places) == (r['action'], r['destination'] if r['action'] in gl.ROUTE_ACTIONS else '', r['item'])


def _rec(**kw):
    return {'text': 'where are the bananas', 'lang': 'en', 'domain': 'supermarket', 'action': 'directions',
            'destination': 'fresh-produce-section', 'item': 'bananas', **kw}


def test_score_counts_item_and_unsafe_errors():
    recs = [_rec(), _rec(), _rec(action='remark', destination='', item=''),
            _rec(text='the pharmacy', action='unknown_place', destination='', item='pharmacy')]
    outs = [('directions', 'fresh-produce-section', 'bananas'),      # right
            ('directions', 'bakery', 'Bananas'),                     # item ok (case), guessed destination differs
            ('directions', 'bakery', ''),                            # a remark turned into directions: unsafe
            ('unknown_place', '', 'chemist')]                        # item not from the words
    m = gd.score(recs, outs)
    assert m['full_acc'] == 0.25 and m['action_acc'] == 0.75
    assert m['guessed_dest_acc'] == 0.5 and m['named_dest_acc'] is None and m['item_acc'] == 2 / 3
    assert m['unsafe_errors'] == {'remark->directions': 1, 'item-not-from-words': 1}
    assert m['by_domain'] == {'supermarket': 0.25}


def test_score_handles_unparsable_output():
    m = gd.score([_rec()], [None])
    assert m['valid'] == 0 and m['full_acc'] == 0 and m['failures'][0]['got'] == ['INVALID', '', '']
