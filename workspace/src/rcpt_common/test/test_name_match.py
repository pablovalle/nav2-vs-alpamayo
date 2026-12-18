from rcpt_common.name_match import canonicalize, find_names, is_like

# How the NeMo ASR wrote "Itziar" (TTS -> ASR probe and a demo, 2026-11-19)
HEARD = ['itziar', 'Itziar', 'itzia', 'ipcia', 'izcia', 'izar', 'igciar', 'itziak', 'itziarren', 'itzear']


def test_asr_spellings_of_itziar_match():
    assert all(is_like(w, 'Itziar') for w in HEARD)


def test_common_words_do_not_match_itziar():
    for w in ['izan', 'zer', 'ziur', 'isla', 'asia', 'hizia', 'sí', 'ser', 'hiciera', 'iniciar', 'esta', 'aizu', 'y']:
        assert not is_like(w, 'Itziar'), w


def test_robot_keeps_its_prefix_rule_and_misreadings():
    assert all(is_like(w, 'robot') for w in ['robot', 'Robot', 'robota', 'robotari', 'robos', 'robo'])
    assert not any(is_like(w, 'robot') for w in ['rob', 'roba', 'rabo', 'lobo'])


def test_y_joined_to_the_next_word():
    assert find_names('y ziar, ¿dónde está la biblioteca?', ('itziar',)) == [(0, 6, 'itziar')]
    assert find_names('y sigue recto', ('itziar',)) == []
    assert find_names('patatas y zanahorias', ('itziar',)) == []


def test_canonicalize():
    assert canonicalize('oye izcia, llévame a la secretaría', ('robot', 'Itziar')) == 'oye itziar, llévame a la secretaría'
    assert canonicalize('y ziar para', ('Itziar',)) == 'itziar para'
    assert canonicalize('dónde está la biblioteca', ('Itziar',)) == 'dónde está la biblioteca'
