from pathlib import Path

from rcpt_common.floor_map import load_floor_map
from rcpt_safety.validator import validate

FM = load_floor_map(Path(__file__).parents[2] / 'rcpt_bringup' / 'maps' / 'example_floor.yaml')


def test_known_destination_is_canonicalised():
    v = validate('directions', 'Biblioteca', FM)
    assert (v.action, v.destination, v.reason) == ('directions', 'library', '')


def test_hallucinated_destination_becomes_unknown_place():
    v = validate('directions', 'room 9.99', FM)
    assert v.action == 'unknown_place' and v.reason


def test_escort_outside_supervised_route_downgrades_to_direct():
    v = validate('escort', 'library', FM, escort_places=['2.14', '2.15'])
    assert v.action == 'directions' and v.destination == 'library' and v.reason
    assert validate('escort', '2.14', FM, escort_places=['2.14']).action == 'escort'


def test_unlisted_action_refused():
    assert validate('open_door', '', FM).action == 'request'



def test_item_is_kept_only_if_it_was_said():
    from rcpt_safety.validator import item_in
    v = validate('unknown_place', '', FM, item='room 9.99', said='where is room 9.99')
    assert (v.action, v.item, v.reason) == ('unknown_place', 'room 9.99', '')
    v = validate('unknown_place', '', FM, item='pharmacy', said='¿dónde está la farmacia?')   # translated: not copied
    assert v.item == '' and 'not in what was said' in v.reason and v.action == 'unknown_place'
    v = validate('directions', 'library', FM, item='Tahini', said='Where can I find tahini, please?')
    assert (v.action, v.destination, v.item, v.reason) == ('directions', 'library', 'Tahini', '')
    assert validate('greeting', '', FM, item='hello', said='hello').item == ''      # other actions carry no item
    assert item_in('tea', 'i want tea') and not item_in('tea', 'i want a steak')
    assert item_in('aisle 14', 'aisle, 14') and not item_in('9.99', 'room 9 99')
    assert not item_in('', 'anything')


def test_confirm_actions_are_checked_like_their_route():
    assert validate('confirm_escort', 'Biblioteca', FM).destination == 'library'
    assert validate('confirm_escort', 'room 9.99', FM).action == 'unknown_place'
    v = validate('confirm_escort', 'library', FM, escort_places=['2.14'])
    assert (v.action, v.destination) == ('confirm_directions', 'library') and v.reason
    assert (validate('yes', '', FM).action, validate('no', '', FM).action) == ('yes', 'no')
