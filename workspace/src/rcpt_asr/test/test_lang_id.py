from rcpt_asr.lang_id import pick_language


def test_confident_language_wins():
    assert pick_language({'eu': 0.99, 'es': 0.01, 'en': 0.0}) == 'eu'
    assert pick_language({'es': 1.0, 'eu': 0.0, 'en': 0.0}, prev='eu') == 'es'


def test_unsure_keeps_the_conversation_language():
    # lingua on "hola": eu 0.46, es 0.35
    assert pick_language({'eu': 0.46, 'es': 0.35, 'en': 0.18}, prev='es') == 'es'


def test_unsure_without_history_takes_the_top_language():
    assert pick_language({'es': 0.52, 'eu': 0.45, 'en': 0.04}) == 'es'


def test_no_words_keeps_the_conversation_language():
    assert pick_language({}, prev='eu') == 'eu'
    assert pick_language({'es': 0.0, 'eu': 0.0, 'en': 0.0}, prev='es') == 'es'
    assert pick_language({}) == ''


def test_acoustic_english_wins_over_a_garbled_transcript():
    # English through the es/eu model: "heawood shi of beagboy ..." (lingua en 0.6, es 0.4)
    assert pick_language({'en': 0.6, 'es': 0.4, 'eu': 0.0}, acoustic={'en': 0.98, 'es': 0.01, 'eu': 0.01}) == 'en'
    assert pick_language({}, prev='es', acoustic={'en': 0.95, 'es': 0.03, 'eu': 0.02}) == 'en'


def test_confident_transcript_beats_unsure_acoustic_english():
    acoustic = {'en': 0.93, 'es': 0.05, 'eu': 0.02}
    assert pick_language({'es': 1.0, 'eu': 0.0, 'en': 0.0}, acoustic=acoustic) == 'es'
    assert pick_language({'es': 1.0, 'eu': 0.0, 'en': 0.0}, acoustic={'en': 0.99, 'es': 0.01, 'eu': 0.0}) == 'en'


def test_english_conversation_stays_english_on_weaker_evidence():
    acoustic = {'en': 0.6, 'es': 0.3, 'eu': 0.1}
    assert pick_language({'es': 0.5, 'eu': 0.3, 'en': 0.2}, prev='en', acoustic=acoustic) == 'en'
    assert pick_language({'es': 0.5, 'eu': 0.3, 'en': 0.2}, prev='', acoustic=acoustic) == 'es'


def test_not_english_falls_back_to_the_acoustic_es_eu_choice():
    # transcript gives nothing usable and the conversation was English: back to es/eu by the acoustic model
    assert pick_language({}, prev='en', acoustic={'en': 0.2, 'es': 0.1, 'eu': 0.7}) == 'eu'


def test_one_word_transcript_does_not_overrule_acoustic_english():
    # "who's there?" -> 'Kuster.' (lingua es 0.81), AmberNet en 0.91
    acoustic = {'en': 0.91, 'es': 0.06, 'eu': 0.03}
    assert pick_language({'es': 0.81, 'eu': 0.1, 'en': 0.09}, prev='eu', acoustic=acoustic, n_words=1) == 'en'
    assert pick_language({'es': 0.81, 'eu': 0.1, 'en': 0.09}, prev='eu', acoustic=acoustic, n_words=4) == 'es'


def test_lower_english_threshold():
    # "hello robot, how are you" -> AmberNet en 0.26 after a Basque conversation
    acoustic = {'en': 0.26, 'es': 0.2, 'eu': 0.54}
    conf = {'en': 0.66, 'eu': 0.2, 'es': 0.14}
    assert pick_language(conf, prev='eu', acoustic=acoustic, n_words=2) == 'eu'
    assert pick_language(conf, prev='eu', acoustic=acoustic, n_words=2, en_min=0.25) == 'en'
