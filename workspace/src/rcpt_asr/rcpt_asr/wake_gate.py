"""Wake-word gate on transcripts: only speech addressed to the robot reaches the NLU.

An English KWS model (sherpa-onnx GigaSpeech) missed a Spanish "robot" (0/4 at its default settings), while the NeMo
ASR heard it, so the name is spotted in the transcript instead. A transcript passes when it contains a wake word or
something that sounds like one (rcpt_common.name_match: Basque endings like "robota", and the ASR's spellings of
"Itziar": "izcia", "y ziar", ...) or arrives within `window_s` of the last one that passed; each pass extends the window. Fixed commands ("para", "gelditu") are let through by the node regardless.
"""
from __future__ import annotations

from rcpt_common.floor_map import normalize
from rcpt_common.name_match import find_names


class WakeGate:
    def __init__(self, words: tuple[str, ...] = ('robot',), window_s: float = 10.0):
        self.words = tuple(normalize(w.strip()) for w in words if w.strip())
        self.window_s = window_s
        self._awake_until = float('-inf')

    @property
    def enabled(self) -> bool:
        return bool(self.words)

    def has_wake_word(self, text: str) -> bool:
        return bool(find_names(text, self.words))

    def awake(self, now: float) -> bool:
        return now < self._awake_until

    def check(self, text: str, now: float) -> bool:
        """True if the transcript should go on to the NLU. Updates the awake window."""
        if not self.enabled:
            return True
        if self.has_wake_word(text) or self.awake(now):
            self._awake_until = now + self.window_s
            return True
        return False
