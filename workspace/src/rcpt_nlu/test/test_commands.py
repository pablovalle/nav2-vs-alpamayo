from rcpt_nlu.commands import match_answer, match_command, strip_address


def test_stop_and_resume_in_three_languages():
    for text in ('Stop!', 'Para', 'párate, por favor', 'Gelditu', 'espera'):
        assert match_command(text) == 'stop', text
    for text in ('continue', 'Sigue', 'continúa', 'jarraitu mesedez', 'vale, seguimos'):
        assert match_command(text) == 'resume', text


def test_robot_name_is_ignored():
    assert match_command('Txuri, para', ('Txuri',)) == 'stop'
    assert match_command('Txuri para') is None


def test_misheard_robot_name_is_ignored():
    for text in ('oye robos para', 'roboto para', 'robo, espera', 'robots gelditu'):
        assert match_command(text) == 'stop', text
    assert match_command('robos sigue') == 'resume'
    assert match_command('robo para la biblioteca') is None


def test_words_inside_requests_are_not_commands():
    assert match_command('¿cómo voy para la biblioteca?') is None
    assert match_command('sigue recto y gira') is None
    assert match_command('where do I stop the car') is None
    assert match_command('') is None


def test_address_is_stripped():
    assert strip_address('robot un perro es un animal') == 'un perro es un animal'
    assert strip_address('Robot, ¿dónde está la biblioteca?') == '¿dónde está la biblioteca?'
    assert strip_address('oye robot llévame a secretaría') == 'llévame a secretaría'
    assert strip_address('non dago liburutegia robot') == 'non dago liburutegia'
    assert strip_address('Txuri, para', ('robot', 'Txuri')) == 'para'


def test_name_inside_or_alone_is_kept():
    assert strip_address('robota zara benetan?') == 'robota zara benetan?'
    assert strip_address('eres un robot muy majo') == 'eres un robot muy majo'
    assert strip_address('hola robot') == 'hola'
    assert strip_address('robot') == 'robot'
    assert strip_address('robots are cool') == 'robots are cool'


def test_yes_no_answers():
    for text in ('Sí', 'si, por favor', 'vale', 'Bai', 'yes', 'eso es', 'robot, sí', 'Ados'):
        assert match_answer(text) == 'yes', text
    for text in ('No', 'no, gracias', 'Ez', 'nope', 'ese no'):
        assert match_answer(text) == 'no', text
    for text in ('sí, llévame', 'no sé', 'para', 'la biblioteca'):
        assert match_answer(text) is None, text
    assert match_answer('Itziar, bai', ('Itziar',)) == 'yes'
