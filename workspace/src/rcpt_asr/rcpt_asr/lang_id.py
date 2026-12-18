"""Which language an utterance is in, from text language-ID confidences on the es/eu transcript, optionally an
acoustic language-ID model's es/eu/en probabilities, and the conversation's language so far.

Pure logic, shared by nemo_server.py (lingua on the transcript, NeMo AmberNet on the audio) and the tests.
Text LID is near perfect on full es/eu sentences but unsure on one or two words ("hola" scores eu 0.46, "1.07"
nothing), so a conversation keeps its language unless a transcript is confidently in another one. On
eval/lid_bench.py's transcripts a threshold of 0.8 holds back 4/200 whole es/eu clips and wrongly switches none
(1.5 s crops: 4/191).
The es/eu model turns English into gibberish, so English comes from the acoustic model: en when its probability is
>= EN_MIN (EN_KEEP if the conversation is already in English), unless the transcript is confidently es/eu (at least
SURE_WORDS words: one garbled word like 'Kuster' for "who's there" is no evidence) and the acoustic model is below
EN_STRONG. Replayed on lid_bench's 100 clips/language (eval/results/lid_bench*.json): 0.990 on whole clips and 3 s,
0.940 on 1.5 s crops (English 100/100), 0.783 on 1 s. That English is native read speech; accented English gets
lower acoustic scores (a Basque speaker's "hello robot, how are you": 0.26). Lowering EN_MIN to 0.25 costs es/eu on
short clips (1.5 s mid-conversation es 94 -> 89, 1 s 88 -> 67), so it is a server flag (`--en-min`), not the default.
"""
from __future__ import annotations

MIN_SWITCH_CONF = 0.8
EN_MIN, EN_STRONG, EN_KEEP, SURE_WORDS = 0.9, 0.97, 0.5, 2


def pick_language(conf: dict[str, float], prev: str = '', acoustic: dict[str, float] | None = None,
                  min_conf: float = MIN_SWITCH_CONF, n_words: int = SURE_WORDS, en_min: float = EN_MIN,
                  en_strong: float = EN_STRONG) -> str:
    """conf: language -> text LID confidence (empty or all zero when the text has no words). prev: the
    conversation's language ('' at its start). acoustic: es/eu/en -> probability, or None without an acoustic
    model. n_words: words in the transcript conf came from. Returns '' only when nothing points anywhere."""
    top = max(conf, key=conf.get) if conf else ''
    if not top or conf[top] <= 0:
        text = prev
    elif prev and top != prev and conf[top] < min_conf:
        text = prev
    else:
        text = top
    if acoustic is None:
        return text
    sure = text in ('es', 'eu') and conf.get(text, 0.0) >= min_conf and n_words >= SURE_WORDS
    en = acoustic.get('en', 0.0)
    if en >= (min(EN_KEEP, en_min) if prev == 'en' else en_min) and (not sure or en >= en_strong):
        return 'en'
    if text in ('es', 'eu'):
        return text
    return max(('es', 'eu'), key=lambda l: acoustic.get(l, 0.0))
