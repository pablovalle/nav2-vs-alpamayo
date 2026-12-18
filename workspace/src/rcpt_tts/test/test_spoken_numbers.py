import pytest

from rcpt_tts.spoken_numbers import basque, spanish, spell_numbers


@pytest.mark.parametrize('n,words', [
    (0, 'cero'), (1, 'uno'), (16, 'dieciséis'), (21, 'veintiuno'), (22, 'veintidós'), (30, 'treinta'),
    (31, 'treinta y uno'), (99, 'noventa y nueve'), (100, 'cien'), (101, 'ciento uno'), (115, 'ciento quince'),
    (200, 'doscientos'), (555, 'quinientos cincuenta y cinco'), (1000, 'mil'), (1001, 'mil uno'),
    (2026, 'dos mil veintiséis'), (21000, 'veintiún mil'), (31000, 'treinta y un mil'),
    (100000, 'cien mil'), (999999, 'novecientos noventa y nueve mil novecientos noventa y nueve'),
])
def test_spanish(n, words):
    assert spanish(n) == words


@pytest.mark.parametrize('n,words', [
    (0, 'zero'), (1, 'bat'), (14, 'hamalau'), (16, 'hamasei'), (20, 'hogei'), (22, 'hogeita bi'),
    (30, 'hogeita hamar'), (40, 'berrogei'), (50, 'berrogeita hamar'), (75, 'hirurogeita hamabost'),
    (99, 'laurogeita hemeretzi'), (100, 'ehun'), (101, 'ehun eta bat'), (125, 'ehun eta hogeita bost'),
    (200, 'berrehun'), (1000, 'mila'), (1500, 'mila eta bostehun'),
    (1984, 'mila bederatziehun eta laurogeita lau'), (2025, 'bi mila eta hogeita bost'), (3000, 'hiru mila'),
])
def test_basque(n, words):
    assert basque(n) == words


def test_spell_numbers_in_text():
    assert spell_numbers('Camina 16 metros, luego camina 2 metros.', 'es') == \
        'Camina dieciséis metros, luego camina dos metros.'
    assert spell_numbers('16 metro ibili; ondoren 4 metro ibili.', 'eu') == 'hamasei metro ibili; ondoren lau metro ibili.'
    assert spell_numbers('El aula 2.14 está aquí.', 'es') == 'El aula dos punto catorce está aquí.'
    assert spell_numbers('2.14 gela', 'eu') == 'bi puntu hamalau gela'
    assert spell_numbers('aula 2.05', 'es') == 'aula dos punto cero cinco'
    assert spell_numbers('Room 2.14', 'en') == 'Room 2.14'
    assert spell_numbers('código B12 y 1234567', 'es') == 'código B12 y 1234567'   # glued to letters / too long
