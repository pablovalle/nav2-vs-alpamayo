"""Text handling before the SLM: fixed control commands (stopping must not wait seconds for a model) and
removing the robot's name when the person addresses it.

Only a whole utterance counts as a command ("para", "sigue por favor"), never a word inside a request: Spanish
"para" is also a preposition ("¿cómo voy para la biblioteca?").
"""
from __future__ import annotations

import re

from rcpt_common.floor_map import normalize

COMMANDS = {
    'stop': {'stop', 'wait', 'stop please', 'para', 'parate', 'detente', 'espera', 'quieto', 'gelditu', 'itxaron',
             'geldi', 'stop stop', 'para para'},
    'resume': {'continue', 'go on', 'resume', 'keep going', 'sigue', 'continua', 'seguimos', 'vamos', 'adelante',
               'jarraitu', 'segi', 'aurrera', 'jarraitu dezagun'},
}
_FILLER = {'por', 'favor', 'please', 'mesedez', 'vale', 'ok', 'okay', 'oye', 'hey', 'eh', 'ya', 'robot'}
# The ASR's misreadings of "robot" ("oye robos para", 2026-11-19, mid-guide): only ever filler around a command.
_ROBOT_LIKE = re.compile(r'robo\w*|rob')


# Answers to the robot's fixed "Do you mean {place}?" (confirm_place), matched only while it waits for one
# (dialogue/confirming): at any other time "vale" or "sí" go to the SLM as before. Whole utterances only, like COMMANDS;
# "sí, llévame" is not an answer here (the SLM labels it).
ANSWERS = {
    'yes': {'si', 'yes', 'yeah', 'yep', 'sure', 'bai', 'baietz', 'vale', 'ok', 'okay', 'claro', 'eso', 'exacto',
            'correcto', 'de acuerdo', 'si si', 'bai bai', 'eso es', 'hori', 'hori da', 'ados', 'right', 'correct',
            'that one', 'yes please', 'si gracias', 'bai eskerrik asko'},
    'no': {'no', 'nope', 'ez', 'ezta', 'no no', 'ez ez', 'no gracias', 'no thanks', 'ez eskerrik asko', 'tampoco',
           'not that one', 'ese no', 'hori ez'},
}
_ANSWER_FILLER = {'por', 'favor', 'please', 'mesedez', 'oye', 'hey', 'eh', 'robot'}


def match_answer(text: str, extra_filler: tuple[str, ...] = ()) -> str | None:
    """'yes' | 'no' | None for a whole-utterance answer to a yes/no question."""
    filler = _ANSWER_FILLER | {normalize(w) for w in extra_filler}
    words = [w for w in re.findall(r'\w+', normalize(text)) if w not in filler and not _ROBOT_LIKE.fullmatch(w)]
    utterance = ' '.join(words)
    for answer, phrases in ANSWERS.items():
        if utterance in phrases:
            return answer
    return None


def match_command(text: str, extra_filler: tuple[str, ...] = ()) -> str | None:
    """'stop' | 'resume' | None. `extra_filler` = words to ignore, e.g. the robot's name."""
    filler = _FILLER | {normalize(w) for w in extra_filler}
    words = [w for w in re.findall(r'\w+', normalize(text)) if w not in filler and not _ROBOT_LIKE.fullmatch(w)]
    utterance = ' '.join(words)
    for action, phrases in COMMANDS.items():
        if utterance in phrases:
            return action
    return None


_CALL = r'(?:(?:oye|hey|ey|eh|aizu)\W+)?'   # "oye robot, ...", "aizu robot ..."


def strip_address(text: str, names: tuple[str, ...] = ('robot',)) -> str:
    """The utterance without the robot's name used as a vocative at its start or end ("Robot, un perro es un
    animal" -> "un perro es un animal"). The wake word makes speech start with it, but the training data
    hardly ever does, and with it the model reads statements as questions. Only the bare name is removed:
    "robota zara?" ("are you a robot?") stays. Text that is only the name is returned unchanged."""
    name = '|'.join(re.escape(n.strip()) for n in names if n.strip())
    if not name:
        return text
    out = re.sub(rf'^\W*{_CALL}(?:{name})\b[\s,.!:;]*(?=\S)', '', text, flags=re.I)
    out = re.sub(rf'(?<=\w)[\s,]+(?:{name})\W*$', '', out, flags=re.I)
    return out if out.strip() else text
