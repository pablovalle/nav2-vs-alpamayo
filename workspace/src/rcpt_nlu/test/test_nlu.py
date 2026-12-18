import json

from rcpt_nlu.backends import RuleBackend
from rcpt_nlu.schema import parse_intent_json

PLACES = ['library', 'biblioteca', '2.14', 'entrance']


def infer(text):
    return json.loads(RuleBackend().infer(text, PLACES))


def test_rule_direct_escort_info():
    assert infer('Where is the library?')['action'] == 'directions'
    assert infer('Please take me to the library')['action'] == 'escort'
    assert infer('When does the cafeteria open')['action'] == 'question'
    assert infer('blah')['action'] == 'unclear'
    assert infer('where is the physics lab')['action'] == 'unknown_place'
    assert infer('take me to the pharmacy')['action'] == 'unknown_place'


def test_rule_greeting_offensive():
    assert infer('Kaixo!')['action'] == 'greeting'
    assert infer('ok gracias, adiós')['action'] == 'remark'
    assert infer('shut up you stupid robot, where is the library')['action'] == 'abuse'
    assert infer('Cállate, tontísimo')['action'] == 'abuse'
    assert not parse_intent_json('{"action": "smalltalk", "destination": ""}').valid


def test_spanish_motion_imperatives_are_escort_not_directions():
    for text in ['Ve a la biblioteca.', 'Vete a la biblioteca.', 'Acércate a la biblioteca.',
                 'Dirígete hacia la biblioteca.', 'Por favor, ve a la biblioteca.']:
        assert infer(text)['action'] == 'escort'
    assert infer('Vete al laboratorio de química.')['action'] == 'unknown_place'
    assert infer('¿Cómo voy para la biblioteca?')['action'] == 'directions'


def test_parse_valid_and_wrapped_json():
    p = parse_intent_json('Sure! {"action": "directions", "destination": "library", "query": ""} done')
    assert p.valid and p.action == 'directions' and p.destination == 'library'


def test_parse_rejects_garbage_and_bad_actions():
    assert not parse_intent_json('no json here').valid
    assert not parse_intent_json('{"action": "open_door", "destination": "", "query": ""}').valid
    assert not parse_intent_json('{"action": "directions", "destination": 5, "query": ""}').valid
    assert parse_intent_json('{"action": "open_door"}').action == 'unclear'
