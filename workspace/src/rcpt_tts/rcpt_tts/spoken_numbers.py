"""Digits -> words in Spanish and Basque, for TTS engines that read only what is written (Pocket TTS: "16" came out
as "en serie" / "perpasemetros"). Integers up to 999 999 and decimals like the room "2.14" ("dos punto catorce",
"bi puntu hamalau"); anything longer is left as digits. Pure logic, no ROS."""
from __future__ import annotations

import re

_ES_UNITS = ('cero uno dos tres cuatro cinco seis siete ocho nueve diez once doce trece catorce quince dieciséis '
             'diecisiete dieciocho diecinueve veinte veintiuno veintidós veintitrés veinticuatro veinticinco '
             'veintiséis veintisiete veintiocho veintinueve').split()
_ES_TENS = {3: 'treinta', 4: 'cuarenta', 5: 'cincuenta', 6: 'sesenta', 7: 'setenta', 8: 'ochenta', 9: 'noventa'}
_ES_HUNDREDS = {1: 'ciento', 2: 'doscientos', 3: 'trescientos', 4: 'cuatrocientos', 5: 'quinientos',
                6: 'seiscientos', 7: 'setecientos', 8: 'ochocientos', 9: 'novecientos'}

_EU_UNITS = ('zero bat bi hiru lau bost sei zazpi zortzi bederatzi hamar hamaika hamabi hamahiru hamalau hamabost '
             'hamasei hamazazpi hemezortzi hemeretzi').split()
_EU_SCORES = {1: 'hogei', 2: 'berrogei', 3: 'hirurogei', 4: 'laurogei'}
_EU_HUNDREDS = {1: 'ehun', 2: 'berrehun', 3: 'hirurehun', 4: 'laurehun', 5: 'bostehun', 6: 'seiehun',
                7: 'zazpiehun', 8: 'zortziehun', 9: 'bederatziehun'}


def _es_below_1000(n: int) -> str:
    if n < 30:
        return _ES_UNITS[n]
    if n < 100:
        tens, unit = divmod(n, 10)
        return _ES_TENS[tens] + (f' y {_ES_UNITS[unit]}' if unit else '')
    if n == 100:
        return 'cien'
    hundreds, rest = divmod(n, 100)
    return _ES_HUNDREDS[hundreds] + (f' {_es_below_1000(rest)}' if rest else '')


def spanish(n: int) -> str:
    if n < 1000:
        return _es_below_1000(n)
    thousands, rest = divmod(n, 1000)
    # "un"/"veintiún" before "mil": veintiún mil, treinta y un mil
    head = '' if thousands == 1 else re.sub(r'uno$', 'ún' if thousands == 21 else 'un', _es_below_1000(thousands)) + ' '
    return head + 'mil' + (f' {_es_below_1000(rest)}' if rest else '')


def _eu_below_100(n: int) -> str:
    if n < 20:
        return _EU_UNITS[n]
    scores, rest = divmod(n, 20)
    return _EU_SCORES[scores] + (f'ta {_EU_UNITS[rest]}' if rest else '')


def _eu_below_1000(n: int) -> str:
    if n < 100:
        return _eu_below_100(n)
    hundreds, rest = divmod(n, 100)
    return _EU_HUNDREDS[hundreds] + (f' eta {_eu_below_100(rest)}' if rest else '')


def basque(n: int) -> str:
    if n < 1000:
        return _eu_below_1000(n)
    thousands, rest = divmod(n, 1000)
    head = 'mila' if thousands == 1 else f'{_eu_below_1000(thousands)} mila'
    if not rest:
        return head
    # 1984: mila bederatziehun eta laurogeita lau; 2025: bi mila eta hogeita bost; 1500: mila eta bostehun
    joined = ' eta ' if rest < 100 or rest % 100 == 0 else ' '
    return head + joined + _eu_below_1000(rest)


SPELL = {'es': spanish, 'eu': basque}
POINT = {'es': 'punto', 'eu': 'puntu'}
_NUMBER = re.compile(r'(?<![\w.])(\d{1,6})(?:\.(\d{1,6}))?(?![\w]|\.\d)')


def spell_numbers(text: str, lang: str) -> str:
    """'camina 16 metros' -> 'camina dieciséis metros'; '2.14' -> 'dos punto catorce' (rooms; decimals are read
    as two numbers, as people say them). Languages other than es/eu are returned unchanged."""
    spell = SPELL.get(lang)
    if spell is None:
        return text

    def one(m: re.Match) -> str:
        whole = spell(int(m.group(1)))
        if m.group(2) is None:
            return whole
        frac = m.group(2)
        # leading zeros are read one by one: 2.05 -> dos punto cero cinco
        zeros = len(frac) - len(frac.lstrip('0'))
        rest = frac.lstrip('0')
        words = [spell(0)] * zeros + ([spell(int(rest))] if rest else [])
        return f'{whole} {POINT[lang]} ' + ' '.join(words)

    return _NUMBER.sub(one, text)
