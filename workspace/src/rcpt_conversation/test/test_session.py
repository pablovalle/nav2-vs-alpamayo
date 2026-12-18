import json

from rcpt_conversation.session import MAX_SAY_CHARS, Reply, SentenceSplitter, Session, clean_speech

PLACES = {'library': {'en': 'the library', 'es': 'biblioteca', 'eu': 'liburutegi'}, '2.14': {'en': 'room 2.14'}}


def session(**kw):
    return Session(PLACES, 'question', '¿dónde se estudia?', 'es', **kw)


def call(name, **args):
    return {'content': None, 'tool_calls': [{'id': 'c1', 'type': 'function',
                                             'function': {'name': name, 'arguments': json.dumps(args)}}]}


def test_request_has_prompt_turn_and_place_enum():
    body = session().request()
    assert [m['role'] for m in body['messages']] == ['system', 'user']
    assert 'biblioteca' in body['messages'][0]['content']
    enum = body['tools'][0]['function']['parameters']['properties']['place']['enum']
    assert enum == ['library', '2.14']


def test_text_reply_goes_on_and_is_kept_in_history():
    s = session()
    assert s.on_message({'content': '¿Quieres un sitio en silencio?'}) == Reply('¿Quieres un sitio en silencio?')
    s.add_turn('sí', 'es')
    assert [m['role'] for m in s.request()['messages']] == ['system', 'user', 'assistant', 'user']


def test_tool_calls_become_intents_and_end():
    assert session().on_message(call('give_directions', place='library')) == Reply('', 'directions', 'library', 'tool')
    # the visitor never named 2.14 ("¿dónde se estudia?"): the robot asks first (confirm_place, Grounding)
    assert session().on_message(call('escort', place='2.14')) == Reply('', 'confirm_escort', '2.14', 'tool')


def test_invented_place_or_tool_ends_without_action():
    assert session().on_message(call('escort', place='rectorado')) == Reply(end='bad_tool')
    assert session().on_message(call('open_door')) == Reply(end='bad_tool')
    bad = {'tool_calls': [{'function': {'name': 'escort', 'arguments': 'not json'}}]}
    assert session().on_message(bad) == Reply(end='bad_tool')


def test_end_conversation_says_its_last_words_except_for_abuse():
    assert session().on_message(call('end_conversation', reason='abuse', say='Adiós, maleducado.')) == Reply(end='abuse')
    assert session().on_message(call('end_conversation', reason='done', say='¡Hasta luego!')) == \
        Reply('¡Hasta luego!', end='done')
    msg = {**call('end_conversation', reason='off_topic', say=''), 'content': 'Solo sé indicar sitios.'}
    assert session().on_message(msg) == Reply('Solo sé indicar sitios.', end='off_topic')


def test_resumed_session_keeps_the_tool_call_and_its_result():
    s = session()
    s.on_message(call('give_directions', place='library'))
    s.resume('unknown_place', 'llévame allí', 'es')
    roles = [m['role'] for m in s.request()['messages']]
    assert roles == ['system', 'user', 'assistant', 'tool', 'user']
    assert s.request()['messages'][3]['tool_call_id'] == 'c1' and s.turns == 1 and s.label == 'unknown_place'


def test_empty_answer_and_max_turns_end():
    assert session().on_message({'content': ''}) == Reply(end='empty')
    s = session(max_turns=2)
    assert s.on_message({'content': 'Vale.'}).end == ''
    s.add_turn('¿y?', 'eu')
    assert s.on_message({'content': 'Ados.'}) == Reply('Ados.', end='max_turns')
    assert s.lang == 'eu'


def test_clean_speech():
    assert clean_speech('**Hola**,\n- primero\n- segundo') == 'Hola, primero segundo'
    long = 'Una frase corta. ' * 40
    out = clean_speech(long)
    assert len(out) <= MAX_SAY_CHARS and out.endswith('.')


def test_search_keeps_the_turn_going_and_feeds_the_result_back():
    s = session()
    assert s.on_message(call('search_knowledge', query='horario biblioteca')) == Reply(search='horario biblioteca')
    s.add_search_result('De 8 a 21.')
    msgs = s.request()['messages']
    assert [m['role'] for m in msgs] == ['system', 'user', 'assistant', 'tool']
    assert msgs[3] == {'role': 'tool', 'tool_call_id': 'c1', 'content': 'De 8 a 21.'}
    assert s.on_message({'content': 'Abre de 8 a 21.'}) == Reply('Abre de 8 a 21.')


def test_searches_are_capped_per_turn():
    s = session()
    for _ in range(2):
        assert s.on_message(call('search_knowledge', query='x')).search == 'x'
        s.add_search_result('nada')
    assert s.on_message(call('search_knowledge', query='x')) == Reply(end='bad_tool')
    s.add_turn('¿y?', 'es')
    assert s.on_message(call('search_knowledge', query='y')).search == 'y'
    assert session().on_message(call('search_knowledge', query=' ')) == Reply(end='bad_tool')


def test_stop_and_resume_tools_become_intents_without_words():
    s = session(guide='library')
    assert 'escorting the visitor to library (biblioteca)' in s.request()['messages'][0]['content']
    assert {t['function']['name'] for t in s.request()['tools']} >= {'stop', 'resume'}
    stop = call('stop')
    stop['content'] = 'Vale, me paro.'
    assert s.on_message(stop) == Reply('', 'stop', end='tool')
    assert session(guide='library').on_message(call('resume')) == Reply('', 'resume', end='tool')
    assert 'escorting' not in session().request()['messages'][0]['content']


def test_resumed_session_learns_about_the_guide():
    s = session()
    s.on_message(call('escort', place='library'))
    s.resume('unclear', 'oye robos para', 'es', guide='library')
    assert 'escorting the visitor to library' in s.request()['messages'][0]['content']
    s.resume('question', 'gracias', 'es')
    assert 'escorting' not in s.request()['messages'][0]['content']


def test_prompt_names_the_visitors_language_and_follows_a_switch():
    assert 'must be in' not in session().request()['messages'][0]['content']   # off by default (cloud model)
    s = session(language_hint=True)
    assert s.request()['messages'][0]['content'].endswith('must be in Spanish.')
    s.on_message({'content': 'Hola'})
    s.add_turn('non dago liburutegia?', 'eu')
    assert s.request()['messages'][0]['content'].endswith('must be in Basque.')


def test_sentence_splitter_streams_sentences_and_keeps_short_ones_together():
    sp = SentenceSplitter(min_chars=30)
    chunks = []
    for piece in ['¡Hola', '! Soy ', 'el robot de recepción', '. Abre de 9.00 ', 'a 14.00 en la sala 2.14. ¿Te', ' llevo?']:
        chunks += sp.feed(piece)
    assert chunks == ['¡Hola! Soy el robot de recepción.', 'Abre de 9.00 a 14.00 en la sala 2.14.']
    assert sp.flush() == ['¿Te llevo?']
    assert sp.flush() == []


def test_sentence_splitter_cuts_a_long_sentence_at_a_comma():
    sp = SentenceSplitter(min_chars=30, max_chars=80)
    text = ('Soy una robot de recepción y puedo darte indicaciones, acompañarte a varios sitios de esta planta '
            'y buscar información. ')
    chunks = []
    for word in text.split(' '):
        chunks += sp.feed(word + ' ')
    assert chunks == ['Soy una robot de recepción y puedo darte indicaciones,',
                      'acompañarte a varios sitios de esta planta y buscar información.']


def test_prompt_explains_the_wake_word_when_the_name_differs():
    assert 'You are Itziar' in session(robot_name='Itziar').system_prompt()
    assert 'misspells your name' in session(robot_name='Itziar').system_prompt()
    assert 'misspells your name' not in session().system_prompt()


def test_prompt_gives_the_robot_a_gender():
    assert 'soy una robot' in session().system_prompt()
    assert 'soy un robot' in session(gender='male').system_prompt()
    assert 'feminine' not in session(gender='').system_prompt()


def test_sentence_splitter_cleans_markdown():
    sp = SentenceSplitter(min_chars=1)
    assert sp.feed('**Vale.** ') == ['Vale.']


def test_escort_only_to_a_place_the_visitor_named():
    named = Session(PLACES, 'request', 'llévame a la biblioteca', 'es')
    assert named.on_message(call('escort', place='library')) == Reply('', 'escort', 'library', 'tool')
    alias = Session(PLACES, 'request', 'take me to the books room', 'en', aliases={'library': ['books room']})
    assert alias.on_message(call('escort', place='library')).action == 'escort'
    number = Session(PLACES, 'request', 'eraman nazazu 2.14ra', 'eu')   # a Basque ending glued to the number
    assert number.on_message(call('escort', place='2.14')).action == 'escort'
    basque = Session(PLACES, 'request', 'liburutegira eraman nazazu', 'eu')
    assert basque.on_message(call('escort', place='library')).action == 'escort'
    other = Session(PLACES, 'request', 'take me to room 2.145', 'en')    # another number is not 2.14
    assert other.on_message(call('escort', place='2.14')).action == 'confirm_escort'
    later = Session(PLACES, 'question', 'busco un sitio para estudiar', 'es')
    later.on_message({'content': '¿Te va bien la biblioteca?'})              # only the robot named it ...
    assert later.on_message(call('escort', place='library')).action == 'confirm_escort'
    later2 = Session(PLACES, 'question', 'busco un sitio para estudiar', 'es')
    later2.on_message({'content': '¿Te va bien la biblioteca?'})
    later2.add_turn('sí, a la biblioteca', 'es')                            # ... until the visitor says it
    assert later2.on_message(call('escort', place='library')).action == 'escort'
    # directions are not checked: saying a route moves nobody
    assert session().on_message(call('give_directions', place='2.14')).action == 'directions'


def test_confirm_place_tool():
    s = session()
    names = [t['function']['name'] for t in s.tools()]
    assert 'confirm_place' in names
    reply = s.on_message({'content': '¿Quieres decir la biblioteca?', 'tool_calls': call('confirm_place', place='library',
                                                                                        then='escort')['tool_calls']})
    assert reply == Reply('', 'confirm_escort', 'library', 'tool')            # the robot's fixed question, not the LLM's
    assert session().on_message(call('confirm_place', place='2.14', then='directions')).action == 'confirm_directions'
    assert session().on_message(call('confirm_place', place='nowhere', then='escort')) == Reply(end='bad_tool')


def test_grammatical_articles_do_not_ground_a_destination():
    from rcpt_conversation.session import Session
    s=Session({'main':{'es':'entrada principal','es_art':'la'},
               'parking':{'es':'entrada del parking','es_art':'la'}},'unclear','No, la otra.','es')
    assert not s.grounded('main') and not s.grounded('parking')
