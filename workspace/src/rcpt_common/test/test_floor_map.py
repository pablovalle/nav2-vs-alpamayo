import math
from pathlib import Path

import pytest
import yaml

from rcpt_common.floor_map import load_floor_map, normalize, render_ascii

MAP = Path(__file__).parents[2] / 'rcpt_bringup' / 'maps' / 'example_floor.yaml'


def test_normalize_strips_accents_and_case():
    assert normalize(' Secretaría ') == 'secretaria'


def test_resolve_aliases():
    fm = load_floor_map(MAP)
    assert fm.resolve('Biblioteca') == 'library'
    assert fm.resolve('room 2.14') == '2.14'
    assert fm.resolve('sarrera') == 'entrance'
    assert fm.resolve('the moon') is None


def test_places_are_on_free_cells():
    fm = load_floor_map(MAP)
    assert all(fm.is_free(x, y) for x, y in fm.places.values())


def test_bad_place_rejected(tmp_path):
    bad = tmp_path / 'm.yaml'
    bad.write_text('start: a\nplaces:\n  a: {x: 0, y: 0}\ngrid: |\n  ##\n  ##\n')
    with pytest.raises(ValueError):
        load_floor_map(bad)


def test_poses_loaded_in_radians():
    fm = load_floor_map(MAP)
    x, y, yaw = fm.poses['library']
    assert (x, y) == (19.0, 5.0)
    assert yaw == pytest.approx(math.pi / 2)


def test_pose_is_optional(tmp_path):
    m = tmp_path / 'm.yaml'
    m.write_text('start: a\nplaces:\n  a: {x: 1, y: 1}\ngrid: |\n  ###\n  #.#\n  ###\n')
    assert load_floor_map(m).poses == {}


def test_spoken_names():
    fm = load_floor_map(MAP)
    assert fm.names['library']['eu'] == 'liburutegi'
    assert fm.resolve('liburutegia') == 'library'


def test_render_ascii_marks_walls_places_and_robot():
    fm = load_floor_map(MAP)
    assert render_ascii(fm, fm.places['entrance']).splitlines() == [
        '##############',
        '#T           #',
        '# ## #### ##T#',
        '# ##T####T## #',
        '#R           #',
        '##############',
    ]
    assert render_ascii(fm, (5, 4)).splitlines()[4] == '#T   R       #'
    assert render_ascii(fm).splitlines()[4] == '#T           #'


def test_legacy_ambiguities_become_context_groups_without_changing_place_aliases(tmp_path):
    data = yaml.safe_load(MAP.read_text())
    data['ambiguities'] = {'arrival': ['entrance', 'library'], 'arrival area': ['entrance', 'library']}
    path = tmp_path / 'map.yaml'
    path.write_text(yaml.safe_dump(data))
    floor = load_floor_map(path)
    assert floor.aliases == load_floor_map(MAP).aliases
    assert floor.resolve_group('arrival area') == 'arrival'
    assert floor.semantic_groups['arrival']['members'] == ['entrance', 'library']
    assert floor.ambiguities['arrival area'] == ('entrance', 'library')


@pytest.mark.parametrize('spec', [
    {'members': ['entrance', 'missing']},
    {'members': ['entrance', 'entrance']},
    {'members': ['entrance', 'library'], 'aliases': ['biblioteca']},
    {'members': ['entrance', 'library'], 'arrival_radius_m': 0},
    {'members': ['entrance', 'library'], 'arrival_radius_m': float('nan')},
])
def test_invalid_context_group_cannot_load(tmp_path, spec):
    data = yaml.safe_load(MAP.read_text())
    data['semantic_groups'] = {'arrival': spec}
    path = tmp_path / 'map.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_floor_map(path)
