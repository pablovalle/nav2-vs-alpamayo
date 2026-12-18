# SPDX-License-Identifier: GPL-3.0-or-later
# (this script imports piper-tts, which is GPL-3.0-or-later because it embeds espeak-ng; the ROS packages never import it)
"""HTTP server for Piper voices, for the tts node's `tts_server` backend (`make tts`, the default engine since 2026-11-20).

Same API as ahotts_server.py: POST /synthesize?language=eu with the UTF-8 text as the body -> audio/wav (16-bit mono),
headers X-Proc-Time and X-Cached; languages without a --voice -> 404. Each voice loads once (onnxruntime, CPU).
Default voices (scripts/piper_setup.sh downloads them, pinned):
  eu  itzune/maider-tts `eu-maider-medium` (HiTZ's maider retrained for Piper on 100k sentences synthesised with it;
      Apache-2.0, voice CC-BY-4.0, credit HiTZ/Aholab, project ILENIA)
  es  rhasspy/piper-voices `es_ES-sharvard-medium`, speaker F (female, Spain; CC-BY-3.0, Sharvard corpus, U. Edinburgh)
Runs in its own venv (piper-tts, ~/.local/share/venvs/piper-tts):
  ~/.local/share/venvs/piper-tts/bin/python src/rcpt_tts/rcpt_tts/piper_server.py \
      --voice eu=~/.local/share/tts/piper/eu-maider/eu-maider-medium.onnx \
      --voice es=~/.local/share/tts/piper/es_ES-sharvard-medium/es_ES-sharvard-medium.onnx:F
"""
from __future__ import annotations

import argparse
import io
import os
import signal
import sys
import threading
import time
import wave
from collections import OrderedDict
from http.server import ThreadingHTTPServer

try:
    from .ahotts_server import clean, make_handler, pad_start
except ImportError:   # run as a script: this file's directory is on sys.path
    from ahotts_server import clean, make_handler, pad_start

VOICES = os.path.expanduser('~/.local/share/tts/piper')
DEFAULT_VOICES = {
    'eu': f'{VOICES}/eu-maider/eu-maider-medium.onnx',
    'es': f'{VOICES}/es_ES-sharvard-medium/es_ES-sharvard-medium.onnx:F',
}


class PiperSynth:
    """voices: language -> 'path/to/voice.onnx[:speaker]' (the .onnx.json next to it); or already loaded objects with
    a piper-like `synthesize_wav(text, wav_file, syn_config=...)` (tests)."""

    def __init__(self, voices: dict, cache_size: int = 256, lead_s: float = 0.1, loader=None):
        self.cache: OrderedDict[tuple[str, str], bytes] = OrderedDict()
        self.cache_size = cache_size
        self.lead_s = lead_s
        self.lock = threading.Lock()
        self.voices = {}
        for lang, spec in voices.items():
            self.voices[lang] = (loader or load_voice)(spec)
        self.locks = {lang: threading.Lock() for lang in self.voices}

    def synthesize(self, text: str, lang: str) -> tuple[bytes, float, bool]:
        """(wav bytes, seconds spent, cached?)."""
        key = (lang, text)
        with self.lock:
            if key in self.cache:
                self.cache.move_to_end(key)
                return self.cache[key], 0.0, True
        voice, config = self.voices[lang]
        t0 = time.monotonic()
        buf = io.BytesIO()
        with self.locks[lang], wave.open(buf, 'wb') as w:
            voice.synthesize_wav(text, w, syn_config=config)
        wav = pad_start(buf.getvalue(), self.lead_s)
        dt = time.monotonic() - t0
        with self.lock:
            self.cache[key] = wav
            while len(self.cache) > self.cache_size:
                self.cache.popitem(last=False)
        return wav, dt, False


def load_voice(spec: str):
    """'voice.onnx[:speaker name or id]' -> (PiperVoice, SynthesisConfig)."""
    from piper.config import SynthesisConfig
    from piper.voice import PiperVoice
    path, _, speaker = os.path.expanduser(spec).partition(':')
    if not os.path.isfile(path) or not os.path.isfile(path + '.json'):
        raise SystemExit(f'missing {path}(.json): run scripts/piper_setup.sh')
    voice = PiperVoice.load(path, path + '.json')
    sid = None
    if speaker:
        ids = voice.config.speaker_id_map
        sid = ids[speaker] if speaker in ids else int(speaker)
    return voice, SynthesisConfig(speaker_id=sid)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--voice', action='append', default=[], metavar='LANG=VOICE.onnx[:SPEAKER]',
                    help='voice per language (default: eu maider, es sharvard F)')
    ap.add_argument('--cache', type=int, default=256, help='synthesised sentences kept in memory')
    ap.add_argument('--lead', type=float, default=0.1, help='seconds of silence before the speech')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8083)
    a = ap.parse_args()
    voices = dict(v.split('=', 1) for v in a.voice) or DEFAULT_VOICES
    t0 = time.monotonic()
    synth = PiperSynth(voices, a.cache, a.lead)
    for lang in synth.voices:   # first call initialises onnxruntime; do it now, not on the first visitor's sentence
        synth.synthesize(clean('Kaixo.' if lang == 'eu' else 'Hola.'), lang)
    print(f'voices loaded in {time.monotonic() - t0:.2f}s', flush=True)
    print(f'piper_server on http://{a.host}:{a.port} voices {voices}', flush=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    ThreadingHTTPServer((a.host, a.port), make_handler(synth)).serve_forever()


if __name__ == '__main__':
    main()
