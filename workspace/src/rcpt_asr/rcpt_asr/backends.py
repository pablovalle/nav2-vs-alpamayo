from __future__ import annotations

import json
import math
import urllib.parse
import urllib.request

import numpy as np


class FasterWhisperBackend:
    def __init__(self, model_size='small', device='cpu', compute_type='int8'):
        from faster_whisper import WhisperModel  # pip: faster-whisper
        self._model = WhisperModel(model_size, device=device, compute_type=compute_type)

    def transcribe(self, pcm16: np.ndarray, sample_rate: int, language: str = '',
                   prev: str = '') -> tuple[str, str, float]:
        """Returns (text, language, confidence). Expects 16 kHz mono int16; language '' = detect (prev unused)."""
        audio = pcm16.astype(np.float32) / 32768.0
        segments, info = self._model.transcribe(audio, language=language or None, beam_size=1,
                                                vad_filter=False)
        segments = list(segments)
        text = ' '.join(s.text.strip() for s in segments).strip()
        conf = float(np.mean([math.exp(s.avg_logprob) for s in segments])) if segments else 0.0
        return text, info.language, conf


class NemoServerBackend:
    """HiTZ NeMo models served by nemo_server.py (`make asr`). language '' = the server detects it from the transcript,
    keeping prev (the conversation's language so far) when unsure. After a detected call, `first_pass` is the es/eu
    model's transcript (the final one may come from another language's model) and `lid` the server's evidence for the
    language it picked (None when the language was set)."""

    def __init__(self, url='http://127.0.0.1:8081', timeout_s=30.0):
        self._url = url.rstrip('/')
        self._timeout = timeout_s
        self.first_pass = ''
        self.lid = None

    def transcribe(self, pcm16: np.ndarray, sample_rate: int, language: str = '',
                   prev: str = '') -> tuple[str, str, float]:
        if sample_rate != 16000:
            raise ValueError(f'nemo_server expects 16 kHz audio, got {sample_rate}')
        req = urllib.request.Request(
            f'{self._url}/transcribe?{urllib.parse.urlencode({"language": language, "prev": prev})}',
            data=pcm16.astype('<i2').tobytes(), headers={'Content-Type': 'application/octet-stream'})
        with urllib.request.urlopen(req, timeout=self._timeout) as r:
            out = json.load(r)
        self.first_pass = out.get('first_text', '')
        self.lid = out.get('lid')
        return out['text'], out['language'], 0.0


def make_backend(name: str, **kw):
    if name == 'none':
        return None
    if name == 'faster_whisper':
        return FasterWhisperBackend(**{k: kw[k] for k in ('model_size', 'device', 'compute_type')})
    if name == 'nemo_server':
        return NemoServerBackend(kw['url'])
    raise ValueError(f'unknown asr backend {name!r} (use none | faster_whisper | nemo_server)')
