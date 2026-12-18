"""Spotting the robot's name in an ASR transcript, which rarely spells it right.

The NeMo models write "Itziar" as itziar, itzia, ipcia, izcia, izar, igciar, itziak, itzear, "y ziar" (TTS -> ASR
probe and a live demo, 2026-11-19). So both sides are folded to a rough sound key (the sibilants tz/ts/tx/ch/z/s/c/x
are one sound, y = i, doubled letters once) and a word matches a name when its key starts with the name's key (Basque
endings: "robota", "itziarren") or is one edit away from it (keys of 4+ letters). A lone "y"/"i" is tried joined to the
next word ("y ziar"). One edit is loose on purpose: a false wake costs one NLU pass, a missed one a visitor ignored.
"""
from __future__ import annotations

import re

from .floor_map import normalize

_DIGRAPHS = ('tz', 'ts', 'tx', 'ch', 'pc', 'gc', 'zc', 'cz', 'ps', 'sz')


def sound_key(word: str) -> str:
    w = normalize(word).replace('y', 'i')
    for d in _DIGRAPHS:
        w = w.replace(d, 's')
    w = re.sub(r'[zcxç]', 's', w)
    return re.sub(r'(.)\1+', r'\1', w)


def _within_one(a: str, b: str) -> bool:
    if abs(len(a) - len(b)) > 1:
        return False
    if len(a) > len(b):
        a, b = b, a
    i = j = edits = 0
    while i < len(a) and j < len(b):
        if a[i] != b[j]:
            edits += 1
            if edits > 1:
                return False
            if len(a) == len(b):
                i += 1
            j += 1
        else:
            i += 1
            j += 1
    return edits + (len(b) - j) + (len(a) - i) <= 1


def is_like(word: str, name: str) -> bool:
    """True if the transcript word `word` is plausibly the name `name`."""
    w, n = sound_key(word), sound_key(name)
    if not w or not n:
        return False
    return w.startswith(n) or (len(w) >= 4 and _within_one(w, n))


def find_names(text: str, names: tuple[str, ...]) -> list[tuple[int, int, str]]:
    """(start, end, name) of every span of `text` that sounds like one of `names`, left to right."""
    names = tuple(n.strip() for n in names if n.strip())
    words = [(m.start(), m.end(), m.group()) for m in re.finditer(r'\w+', text)]
    out, i = [], 0
    while i < len(words):
        start, end, word = words[i]
        hit = next((n for n in names if is_like(word, n)), None)
        if hit:
            out.append((start, end, hit))
        elif normalize(word) in ('y', 'i') and i + 1 < len(words):
            hit = next((n for n in names if is_like(word + words[i + 1][2], n)), None)
            if hit:
                out.append((start, words[i + 1][1], hit))
                i += 1
        i += 1
    return out


def canonicalize(text: str, names: tuple[str, ...]) -> str:
    """`text` with every name-like span replaced by the name itself ("y ziar, para" -> "itziar, para")."""
    for start, end, name in reversed(find_names(text, names)):
        text = text[:start] + name.lower() + text[end:]
    return text
