"""HTTP server for Pocket TTS (Kyutai's ~100 M-parameter streaming TTS) in Basque and Spanish, through onnxruntime
only (no PyTorch, no GPL), for the tts node's `tts_server` backend (`make tts TTS_ENGINE=pocket`, `scripts/orin.sh tts`).

Voices (scripts/pocket_setup.sh puts them in --root, with the runtime):
  eu  itzune/pocket-tts-basque-onnx, voice Maider (HiTZ-Aholab studio corpus); weights CC-BY-4.0
  es  kyutai/pocket-tts-without-voice-cloning `spanish` exported to ONNX by pocket_setup.sh, voice lola; CC-BY-4.0
Runtime: KevinAHM/pocket-tts-onnx `pocket_tts_onnx.py` (Apache-2.0), loaded from --root; needs onnxruntime, numpy,
sentencepiece, safetensors, huggingface_hub. CPU int8 with 4 threads (more is slower): on the Orin ~0.65 s per second of
audio, first audio after ~0.16 s; on this laptop ~0.9 s.

API (as ahotts_server.py / piper_server.py): POST /synthesize?language=eu with the UTF-8 text as the body ->
audio/wav (16-bit mono, 24 kHz), headers X-Proc-Time and X-Cached. With `&stream=1` the body is raw 16-bit mono PCM
(Content-Type audio/L16, header X-Sample-Rate) written as it is generated, until the connection closes, so playback can
start on the first chunk. Text: double quotes dropped (they were misread), digits spelled out (spoken_numbers.py; the model
reads only words). Languages without a --voice -> 404.
"""
from __future__ import annotations

import argparse
import io
import os
import signal
import sys
import threading
import time
import types
import wave
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

try:
    from .spoken_numbers import spell_numbers
except ImportError:   # run as a script: this file's directory is on sys.path
    from spoken_numbers import spell_numbers

ROOT = os.path.expanduser('~/.local/share/tts/pocket')
DEFAULT_VOICES = {'eu': 'basque:voices/Maider.safetensors', 'es': 'spanish:lola.safetensors'}
WARM = {'eu': 'Kaixo.', 'es': 'Hola.'}
QUOTES = str.maketrans('', '', '"“”«»„')


def prepare(text: str, lang: str) -> str:
    """One line, no double quotes, digits as words."""
    return spell_numbers(' '.join(text.translate(QUOTES).split()), lang)


def to_pcm16(chunk) -> bytes:
    import numpy as np
    return (np.clip(chunk, -1.0, 1.0) * 32767).astype('<i2').tobytes()


def wav_bytes(pcm: bytes, rate: int) -> bytes:
    out = io.BytesIO()
    with wave.open(out, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(pcm)
    return out.getvalue()


class PocketSynth:
    """One runtime per language (not thread-safe: one lock each), a shared LRU cache of finished sentences.
    voices: language -> 'bundle:voice path relative to the bundle'; or a `runtimes` dict of ready objects with
    `.stream(text, voice)` and `.sample_rate` (tests)."""

    def __init__(self, root: str = ROOT, voices: dict | None = None, cache_size: int = 256, lead_s: float = 0.1,
                 temperature: float = 0.3, runtimes: dict | None = None, threads: int = 4, arena: bool = False):
        self.cache: OrderedDict[tuple[str, str], bytes] = OrderedDict()
        self.cache_size = cache_size
        self.lead_s = lead_s
        self.lock = threading.Lock()
        self.voices, self.runtimes = {}, {}
        if runtimes is not None:
            self.runtimes = {lang: rt for lang, (rt, _) in runtimes.items()}
            self.voices = {lang: voice for lang, (_, voice) in runtimes.items()}
        else:
            root = os.path.expanduser(root)
            if not os.path.isfile(os.path.join(root, 'pocket_tts_onnx.py')):
                raise SystemExit(f'missing {root}/pocket_tts_onnx.py: run scripts/pocket_setup.sh')
            sys.path.insert(0, root)
            import pocket_tts_onnx
            from pocket_tts_onnx import PocketTTSOnnx
            # the runtime (pinned revision) uses `os` only to size onnxruntime's pool, min(os.cpu_count(), 4)
            pocket_tts_onnx.os = types.SimpleNamespace(cpu_count=lambda: threads)
            if not arena:
                # onnxruntime's CPU arena keeps the peak of every sentence's buffers: +0.7 GB after a few minutes of
                # conversation on the Orin (2026-11-23), where memory is what runs out first
                import onnxruntime as ort

                class Options(ort.SessionOptions):
                    def __init__(self):
                        super().__init__()
                        self.enable_cpu_mem_arena = False

                names = {k: getattr(ort, k) for k in dir(ort) if not k.startswith('__')}
                pocket_tts_onnx.ort = types.SimpleNamespace(**{**names, 'SessionOptions': Options})
            for lang, spec in (voices or DEFAULT_VOICES).items():
                bundle, _, voice = spec.partition(':')
                voice_path = os.path.join(root, bundle, voice)
                if not os.path.isfile(voice_path):
                    raise SystemExit(f'missing {voice_path}: run scripts/pocket_setup.sh')
                self.runtimes[lang] = PocketTTSOnnx(models_dir=root, language=bundle, precision='int8',
                                                    temperature=temperature)
                self.voices[lang] = voice_path
        self.locks = {lang: threading.Lock() for lang in self.runtimes}

    def rate(self, lang: str) -> int:
        return int(self.runtimes[lang].sample_rate)

    def cached(self, text: str, lang: str) -> bytes | None:
        with self.lock:
            pcm = self.cache.get((lang, text))
            if pcm is not None:
                self.cache.move_to_end((lang, text))
            return pcm

    def stream(self, text: str, lang: str):
        """Yields 16-bit PCM byte chunks of `text` (after prepare()) as they are generated; caches the whole."""
        pcm = self.cached(text, lang)
        if pcm is not None:
            yield pcm
            return
        lead = b'\0\0' * int(self.lead_s * self.rate(lang))   # sent with the first audio, not before it
        parts = []
        with self.locks[lang]:
            for chunk in self.runtimes[lang].stream(prepare(text, lang), self.voices[lang]):
                parts.append((b'' if parts else lead) + to_pcm16(chunk))
                yield parts[-1]
        with self.lock:
            self.cache[(lang, text)] = b''.join(parts)
            while len(self.cache) > self.cache_size:
                self.cache.popitem(last=False)

    def synthesize(self, text: str, lang: str) -> tuple[bytes, float, bool]:
        """(wav bytes, seconds spent, cached?)."""
        cached = self.cached(text, lang) is not None
        t0 = time.monotonic()
        pcm = b''.join(self.stream(text, lang))
        return wav_bytes(pcm, self.rate(lang)), time.monotonic() - t0, cached


def make_handler(synth: PocketSynth):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):   # health check
            self._reply(200, b'ok\n', 'text/plain')

        def do_POST(self):
            url = urlparse(self.path)
            if url.path != '/synthesize':
                return self._reply(404, b'POST /synthesize?language=eu[&stream=1]\n', 'text/plain')
            q = parse_qs(url.query)
            lang = q.get('language', [''])[0]
            text = self.rfile.read(int(self.headers.get('Content-Length', 0))).decode('utf-8', 'replace').strip()
            if lang not in synth.runtimes:
                return self._reply(404, f'no voice for language {lang!r}\n'.encode(), 'text/plain')
            if not any(c.isalnum() for c in text):
                return self._reply(400, b'nothing to say\n', 'text/plain')
            if q.get('stream', ['0'])[0] not in ('1', 'true'):
                try:
                    wav, dt, cached = synth.synthesize(text, lang)
                except Exception as e:   # noqa: BLE001 - report any failure to the client
                    return self._reply(500, f'{e}\n'.encode(), 'text/plain')
                self.log_message('%s %.2fs%s %r', lang, dt, ' (cached)' if cached else '', text[:80])
                return self._reply(200, wav, 'audio/wav', {'X-Proc-Time': f'{dt:.3f}', 'X-Cached': str(int(cached))})
            # streamed: HTTP/1.0, no length, the body ends when the connection closes
            cached = synth.cached(text, lang) is not None
            t0 = time.monotonic()
            self.send_response(200)
            self.send_header('Content-Type', f'audio/L16; rate={synth.rate(lang)}; channels=1')
            self.send_header('X-Sample-Rate', str(synth.rate(lang)))
            self.send_header('X-Cached', str(int(cached)))
            self.end_headers()
            first, size = None, 0
            try:
                for pcm in synth.stream(text, lang):
                    self.wfile.write(pcm)
                    self.wfile.flush()
                    size += len(pcm)
                    if first is None and len(pcm) and pcm.strip(b'\0'):
                        first = time.monotonic() - t0
            except (BrokenPipeError, ConnectionResetError):
                self.log_message('%s client left (a newer reply) %r', lang, text[:80])
                return
            took, audio = time.monotonic() - t0, size / 2 / synth.rate(lang)
            # rtf > 1 = generated slower than it plays: the speaker would wait (stutter) mid-sentence
            self.log_message('%s stream %.2fs for %.2fs of audio (rtf %.2f), first audio %.2fs%s %r', lang, took, audio,
                             took / audio if audio else 0, first or 0, ' (cached)' if cached else '', text[:80])

        def _reply(self, code, body, ctype, headers=None):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            for k, v in (headers or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--root', default=ROOT, help='pocket_tts_onnx.py + the bundles (scripts/pocket_setup.sh)')
    ap.add_argument('--voice', action='append', default=[], metavar='LANG=BUNDLE:VOICE',
                    help='e.g. eu=basque:voices/Antton.safetensors (default: eu Maider, es lola)')
    ap.add_argument('--temperature', type=float, default=0.3, help="Kyutai's default; 0.7 read Spanish worse")
    ap.add_argument('--cache', type=int, default=256, help='synthesised sentences kept in memory')
    ap.add_argument('--threads', type=int, default=4, help='onnxruntime threads per session (the runtime caps it at 4)')
    ap.add_argument('--arena', action='store_true', help="keep onnxruntime's CPU memory arena (faster? more memory)")
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8083)
    a = ap.parse_args()
    voices = dict(v.split('=', 1) for v in a.voice) or DEFAULT_VOICES
    t0 = time.monotonic()
    synth = PocketSynth(a.root, voices, a.cache, temperature=a.temperature, threads=a.threads,
                        arena=a.arena)
    for lang in synth.runtimes:   # first call initialises onnxruntime; do it now, not on the first visitor's sentence
        synth.synthesize(WARM.get(lang, 'Hola.'), lang)
    print(f'voices loaded in {time.monotonic() - t0:.2f}s', flush=True)
    print(f'pocket_server on http://{a.host}:{a.port} voices {voices}', flush=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    ThreadingHTTPServer((a.host, a.port), make_handler(synth)).serve_forever()


if __name__ == '__main__':
    main()
