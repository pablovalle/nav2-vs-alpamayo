from rcpt_knowledge.invent import passages, system_prompt, user_prompt


def test_prompts_name_the_floor_and_language():
    assert 'the library' in system_prompt({'library': {'en': 'the library'}, '2.14': {}})
    assert 'Basque' in user_prompt('noiz da azterketa?', 'eu')


def test_passages_one_per_line():
    assert passages('- La secretaría abre a las 9.\n\n* Cierra a las 14.\n') == \
        '- La secretaría abre a las 9.\n- Cierra a las 14.'
    assert passages('') == ''
