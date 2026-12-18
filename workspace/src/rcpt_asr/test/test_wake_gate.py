from rcpt_asr.wake_gate import WakeGate


def test_name_opens_the_window_and_speech_inside_it_passes():
    g = WakeGate(('robot',), window_s=10.0)
    assert not g.check('dónde está la biblioteca', 0.0)
    assert g.check('Robot, ¿dónde está la biblioteca?', 1.0)
    assert g.check('y la cafetería', 8.0)           # within 10 s of the last pass
    assert g.check('gracias', 17.0)                 # the previous pass extended the window
    assert not g.check('qué hora es', 30.0)


def test_basque_forms_and_accents_count():
    g = WakeGate(('Robot',))
    assert g.check('robota, non dago liburutegia?', 0.0)
    assert WakeGate(('robot',)).check('ROBÓT', 0.0)
    assert not WakeGate(('robot',)).check('el roble', 0.0)


def test_no_words_means_no_gate():
    g = WakeGate(('',))
    assert not g.enabled
    assert g.check('anything', 0.0)


def test_the_asrs_spellings_of_itziar_wake_it():
    # transcripts the NeMo server produced for "Itziar, ..." (2026-11-19)
    for text in ['y ziar dónde está la biblioteca', 'oye izcia llévame a la secretaría', 'itziarren gelditu',
                 'perdona igciar dónde están los baños', 'itzear zer moduz']:
        assert WakeGate(('robot', 'Itziar')).check(text, 0.0), text
    assert not WakeGate(('robot', 'Itziar')).check('dónde está la biblioteca', 0.0)
