from pathlib import Path

import pytest
from rcpt_common.floor_map import load_floor_map

from rcpt_dialogue.fsm import KIND
from rcpt_dialogue.strings import ES_ARTICLES, PHRASES, join_steps, phrase, place_forms


def test_directions_english_and_spanish():
    steps = ['Walk 8 m', 'Turn right', 'Walk 4 m']
    assert join_steps(steps, 'en') == 'walk 8 m, then turn right, then walk 4 m'
    assert join_steps(steps, 'es') == 'camina 8 metros, luego gira a la derecha, luego camina 4 metros'


def test_unsupported_language_falls_back_to_english():
    assert phrase('fr', 'cant_do') == phrase('en', 'cant_do')


def test_every_language_has_the_same_phrases():
    assert PHRASES['es'].keys() == PHRASES['en'].keys() == PHRASES['eu'].keys()


LIBRARY = {'en': 'the library', 'es': 'biblioteca', 'es_art': 'la', 'eu': 'liburutegi'}
MAPS = sorted((Path(__file__).parents[2] / 'rcpt_bringup' / 'maps').glob('*.yaml'))


def test_place_names_per_language():
    assert phrase('en', 'guide_done', **place_forms('library', LIBRARY, 'en')) == 'We have arrived at the library.'
    assert phrase('es', 'guide_done', **place_forms('library', LIBRARY, 'es')) == 'Hemos llegado a la biblioteca.'
    assert phrase('eu', 'guide_done', **place_forms('library', LIBRARY, 'eu')) == 'Liburutegira iritsi gara.'


def test_spanish_articles():
    assert place_forms('x', {'es': 'aula dos', 'es_art': 'el'}, 'es') == {'place': 'el aula dos', 'place_to': 'al aula dos'}
    assert place_forms('x', {'es': 'aseos', 'es_art': 'los'}, 'es')['place_to'] == 'a los aseos'
    assert place_forms('x', {'es': 'Bilbao'}, 'es') == {'place': 'Bilbao', 'place_to': 'a Bilbao'}


@pytest.mark.parametrize('stem, definite, to', [('liburutegi', 'liburutegia', 'liburutegira'), ('gela', 'gela', 'gelara'),
                                                ('abiapuntu', 'abiapuntua', 'abiapuntura'), ('komun', 'komuna', 'komunera')])
def test_basque_forms_from_bare_noun(stem, definite, to):
    assert place_forms('x', {'eu': stem}, 'eu') == {'place': definite, 'place_to': to}


def test_place_without_names_uses_its_id():
    assert place_forms('2.14', {}, 'en') == {'place': '2.14', 'place_to': '2.14'}
    assert place_forms('2.14', {}, 'eu') == {'place': '2.14', 'place_to': '2.14'}


def test_phrases_without_a_place():  # the node passes place '' for greetings, repeats, ...
    for lang in PHRASES:
        assert place_forms('', {}, lang) == {'place': '', 'place_to': ''}


@pytest.mark.parametrize('map_file', MAPS, ids=lambda p: p.name)
def test_map_names_follow_the_format(map_file):
    for place, names in load_floor_map(map_file).names.items():
        assert set(names) == {'en', 'es', 'es_art', 'eu'}, place
        assert names['es_art'] in ES_ARTICLES, place
        assert names['es'].split()[0] not in ES_ARTICLES, f'{place}: article goes in es_art'
        assert not names['eu'].endswith('r'), f'{place}: a final -r may double, _eu_forms cannot tell'
        assert not any(c.isdigit() for k, v in names.items() for c in v), f'{place}: spell numbers out'


def test_greeting_uses_the_robot_name():
    assert 'Txuri' in phrase('es', 'greet', name='Txuri', place='')


def test_fsm_kinds_are_known():
    assert set(KIND.values()) <= {'directions', 'guide', 'stop', 'resume', 'info', 'greet', 'silent', 'unsupported', 'unknown_place', 'offensive',
                                  'confirm', 'yes', 'no'}
