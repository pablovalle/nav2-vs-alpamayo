"""HTTP server for HiTZ/Aholab's VITS voices (aHoTTS), for the tts node's `ahotts_server` backend (`make tts`).

DEMO ONLY, licence: the voices (HiTZ/TTS-eu_maider, -es_laura, ...) and the aHoTTS repo are Apache-2.0, but its `tts`
binary, which does the text front end (normalisation, Basque/Spanish phonetic transcription) and runs the ONNX voice,
is AhoTTS, GPL-3.0+. So this file never links or imports it: it runs the binary as separate processes (one per
language, fed over stdin), and the ROS packages only talk HTTP to this server. Nothing GPL is in this repository;
`scripts/tts_setup.sh` fetches it and builds `unbuf.so` from our scripts/tts_unbuf.c.

No ROS and no third-party imports (stdlib only), so any python3 runs it:
  python3 src/rcpt_tts/rcpt_tts/ahotts_server.py --ahotts ~/.local/share/tts/aHoTTS --voice eu=maider --voice es=laura
POST /synthesize?language=eu with the UTF-8 text as the body -> audio/wav (16-bit mono, 22050 Hz), headers
X-Proc-Time (s spent synthesising) and X-Cached (1 if served from the cache). Languages without a --voice -> 404.
A fresh binary spends ~2 s loading the 113 MB voice, so each language's process stays up (class Voice) and is warmed
at start-up; the robot's fixed phrases are also cached in memory (`--cache` entries, least recently used dropped).
"""
from __future__ import annotations

import argparse
import io
import os
import re
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import wave
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

# language -> (dictionary flag, encoding the binary reads); from aHoTTS's synthesize.py
LANGS = {
    'eu': ('-HDic=ahotts/dicts/eu/eu_dicc', 'iso-8859-1'),
    'es': ('-HDic=ahotts/dicts/es/es_dicc', 'iso-8859-1'),
    'ca': ('-HDic=ahotts/dicts/ca/espeak-ng-data', 'utf-8'),
    'gl': ('-HDicDB=ahotts/dicts/gl/cotovia', 'utf-8'),
}


WARM = {'eu': 'Kaixo.', 'es': 'Hola.', 'ca': 'Hola.', 'gl': 'Ola.'}
QUOTES = str.maketrans('', '', '"\u201c\u201d\u00ab\u00bb')


def clean(text: str) -> str:
    """One line of text (the binary reads stdin up to EOF, newlines would only split sentences), without double quotes,
    which AhoTTS reads aloud ('Esan "jarraitu"' -> "esan komatxo bikoitzak jarraitu ...", es "comillas dobles")."""
    return ' '.join(text.translate(QUOTES).split())


# The binary ends a sentence at these; it emits a line's last sentence only once the next line arrives (and text
# without a final one never), so each line it gets is exactly one sentence, closed by one of them.
SENTENCE_END = re.compile(r'(?:(?<=[.!?:;\u2026])|(?<=[.!?:;\u2026]["\')\]\u00bb]))\s+')


def sentences(text: str) -> list[str]:
    """'Kaixo. Zer moduz' -> ['Kaixo.', 'Zer moduz.']; pieces without a letter or digit are dropped."""
    out = []
    for piece in SENTENCE_END.split(text):
        piece = piece.strip()
        if not re.search(r'\w', piece):
            continue
        out.append(piece if re.search(r'[.!?:;\u2026]["\')\]\u00bb]*$', piece) else piece + '.')
    return out


def pad_start(wav: bytes, seconds: float) -> bytes:
    """Silence before the speech: the Spanish voices start at full level on the first sample, and the first word
    ("Hola") got lost (the ASR missed it; a speaker waking up would too)."""
    if seconds <= 0:
        return wav
    with wave.open(io.BytesIO(wav)) as w:
        params, frames = w.getparams(), w.readframes(w.getnframes())
    out = io.BytesIO()
    with wave.open(out, 'wb') as w:
        w.setparams(params)
        w.writeframes(b'\0' * (int(seconds * params.framerate) * params.sampwidth * params.nchannels) + frames)
    return out.getvalue()


def _wav_format(header: bytes) -> tuple[int, int, int]:
    """(channels, rate, sample width) from a canonical 44-byte wav header."""
    if len(header) < 44 or header[:4] != b'RIFF' or header[8:16] != b'WAVEfmt ' or header[36:40] != b'data':
        raise RuntimeError(f'unexpected wav header {header[:44]!r}')
    channels, rate = struct.unpack('<HI', header[22:28])
    return channels, rate, struct.unpack('<H', header[34:36])[0] // 8


def to_wav(frames: bytes, fmt: tuple[int, int, int]) -> bytes:
    out = io.BytesIO()
    with wave.open(out, 'wb') as w:
        w.setnchannels(fmt[0])
        w.setframerate(fmt[1])
        w.setsampwidth(fmt[2])
        w.writeframes(frames)
    return out.getvalue()


class Voice:
    """One `tts` process for one language, kept running so the 113 MB voice loads once. The binary reads stdin line
    by line and appends each line's audio to its output wav; LD_PRELOAD `unbuf.so` (scripts/tts_unbuf.c, our own code)
    makes that file unbuffered, so a line's audio is complete on disk once the process is back to reading stdin
    (/proc/PID/syscall: read on fd 0). The file is a running log of every sentence: restarted past `max_bytes`.
    Its header says 8000 Hz until the process exits (the real rate is written at close), so the format comes from one
    short one-shot run of the same voice, in the background from construction on."""

    def __init__(self, root: str, lang: str, voice: str, preload: str, timeout_s: float, max_bytes: int):
        self.root, self.lang, self.timeout_s, self.max_bytes = root, lang, timeout_s, max_bytes
        dic, self.enc = LANGS[lang]
        self.cmd = ['./ahotts/tts', f'-Lang={lang}', '-Method=Vits', dic,
                    f'-voice_path={os.path.join("ahotts", "voices", lang, voice)}']
        self.env = {**os.environ, 'LD_PRELOAD': preload,
                    'LD_LIBRARY_PATH': root + os.pathsep + os.environ.get('LD_LIBRARY_PATH', '')}
        shm = '/dev/shm' if os.path.isdir('/dev/shm') else tempfile.gettempdir()
        self.out = os.path.join(shm, f'rcpt_tts_{os.getpid()}_{lang}.wav')
        self.log = self.out[:-4] + '.log'
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.fmt: tuple[int, int, int] | None = None
        self._probe = threading.Thread(target=self._probe_format, daemon=True)
        self._probe.start()

    def _probe_format(self):
        env = {k: v for k, v in self.env.items() if k != 'LD_PRELOAD'}
        with tempfile.NamedTemporaryFile(suffix='.wav', dir=os.path.dirname(self.out)) as f:
            subprocess.run(self.cmd + [f.name], input=(WARM.get(self.lang, 'Kaixo.') + '\n').encode(self.enc),
                           cwd=self.root, env=env, capture_output=True, timeout=self.timeout_s)
            self.fmt = _wav_format(f.read(44))

    def start(self):
        self.stop()
        for f in (self.out, self.log):
            if os.path.exists(f):
                os.remove(f)
        with open(self.log, 'wb') as log:
            self.proc = subprocess.Popen(self.cmd + [self.out], stdin=subprocess.PIPE, stdout=log, stderr=log,
                                         cwd=self.root, env=self.env)

    def stop(self, remove: bool = False):
        if self.proc and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self.proc = None
        for f in (self.out, self.log) if remove else ():
            if os.path.exists(f):
                os.remove(f)

    def _size(self) -> int:
        try:
            return os.path.getsize(self.out)
        except FileNotFoundError:
            return 0

    def _reading_stdin(self) -> bool:
        try:
            with open(f'/proc/{self.proc.pid}/syscall') as f:
                nr, fd = f.read().split()[:2]
            return nr == '0' and int(fd, 16) == 0   # x86-64 read(0, ...)
        except (OSError, ValueError):
            return False

    def synthesize(self, text: str) -> bytes:
        """The wav of `text`, one sentence (line) at a time."""
        pieces = sentences(text)
        if not pieces:
            raise RuntimeError(f'nothing to say in {text!r}')
        with self.lock:
            frames = b''.join(self._line(p) for p in pieces)
        self._probe.join()
        if self.fmt is None:
            raise RuntimeError('could not read the voice\'s wav format')
        return to_wav(frames, self.fmt)

    def _line(self, text: str) -> bytes:
        """Raw audio of one sentence; caller holds the lock."""
        if self.proc is None or self.proc.poll() is not None:
            self.start()
        start = max(self._size(), 44)
        self.proc.stdin.write((text + '\n').encode(self.enc, errors='replace'))
        self.proc.stdin.flush()
        t0 = time.monotonic()
        idle_since = None
        while True:
            time.sleep(0.01)
            if self.proc.poll() is not None:
                self.proc = None
                raise RuntimeError(f'tts exited: {self._log_tail()}')
            size, reading = self._size(), self._reading_stdin()
            if reading and size > start:
                break
            # back to reading without any audio (text with nothing to say): give up after 1 s of that
            idle_since = (idle_since or time.monotonic()) if reading else None
            if idle_since and time.monotonic() - idle_since > 1.0:
                self.start()   # it may be holding the text back: every later sentence would come out shifted
                raise RuntimeError(f'no audio for {text!r}')
            if time.monotonic() - t0 > self.timeout_s:
                self.start()
                raise RuntimeError(f'tts timed out after {self.timeout_s:.0f}s')
        with open(self.out, 'rb') as f:
            f.seek(start)
            frames = f.read(size - start)
        if size > self.max_bytes:
            self.start()   # the voice loads again on the next sentence
        return frames

    def _log_tail(self) -> str:
        try:
            with open(self.log, 'rb') as f:
                return f.read()[-300:].decode(errors='replace').strip()
        except OSError:
            return ''


class Synth:
    def __init__(self, root: str, voices: dict[str, str], cache_size: int, timeout_s: float = 60.0, lead_s: float = 0.25,
                 preload: str = '', max_bytes: int = 64 << 20):
        self.root = os.path.abspath(os.path.expanduser(root))
        self.cache: OrderedDict[tuple[str, str], bytes] = OrderedDict()
        self.cache_size = cache_size
        self.lead_s = lead_s
        self.lock = threading.Lock()
        preload = os.path.abspath(os.path.expanduser(preload or os.path.join(self.root, 'unbuf.so')))
        if not os.path.isfile(preload):
            raise SystemExit(f'missing {preload}: run scripts/tts_setup.sh')
        for lang, voice in voices.items():
            if lang not in LANGS:
                raise SystemExit(f'unknown language {lang!r} (known: {", ".join(LANGS)})')
            onnx = os.path.join(self.root, 'ahotts', 'voices', lang, voice, 'vits.onnx')
            if not os.path.isfile(onnx):
                raise SystemExit(f'missing {onnx}: run scripts/tts_setup.sh')
        self.voices = {lang: Voice(self.root, lang, voice, preload, timeout_s, max_bytes) for lang, voice in voices.items()}

    def close(self):
        for v in self.voices.values():
            v.stop(remove=True)

    def synthesize(self, text: str, lang: str) -> tuple[bytes, float, bool]:
        """(wav bytes, seconds spent, cached?)."""
        key = (lang, text)
        with self.lock:
            if key in self.cache:
                self.cache.move_to_end(key)
                return self.cache[key], 0.0, True
        t0 = time.monotonic()
        wav = pad_start(self.voices[lang].synthesize(text), self.lead_s)
        dt = time.monotonic() - t0
        with self.lock:
            self.cache[key] = wav
            while len(self.cache) > self.cache_size:
                self.cache.popitem(last=False)
        return wav, dt, False


def make_handler(synth: Synth):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):   # health check
            self._reply(200, b'ok\n', 'text/plain')

        def do_POST(self):
            url = urlparse(self.path)
            if url.path != '/synthesize':
                return self._reply(404, b'POST /synthesize?language=eu\n', 'text/plain')
            lang = parse_qs(url.query).get('language', [''])[0]
            text = clean(self.rfile.read(int(self.headers.get('Content-Length', 0))).decode('utf-8', 'replace'))
            if lang not in synth.voices:
                return self._reply(404, f'no voice for language {lang!r}\n'.encode(), 'text/plain')
            if not text:
                return self._reply(400, b'empty text\n', 'text/plain')
            try:
                wav, dt, cached = synth.synthesize(text, lang)
            except Exception as e:   # noqa: BLE001 - report any failure to the client
                return self._reply(500, f'{e}\n'.encode(), 'text/plain')
            self.log_message('%s %.2fs%s %r', lang, dt, ' (cached)' if cached else '', text[:80])
            self._reply(200, wav, 'audio/wav', {'X-Proc-Time': f'{dt:.3f}', 'X-Cached': str(int(cached))})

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
    ap.add_argument('--ahotts', default='~/.local/share/tts/aHoTTS', help='aHoTTS checkout with voices (scripts/tts_setup.sh)')
    ap.add_argument('--voice', action='append', default=[], metavar='LANG=NAME',
                    help='voice per language, e.g. eu=maider es=laura (default: both of those)')
    ap.add_argument('--cache', type=int, default=256, help='synthesised sentences kept in memory')
    ap.add_argument('--lead', type=float, default=0.25, help='seconds of silence before the speech')
    ap.add_argument('--warm', action='append', default=[], metavar='LANG=TEXT',
                    help='synthesise at start-up (cache); every language is warmed with a short word anyway')
    ap.add_argument('--preload', default='', help='unbuf.so (default: in --ahotts)')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8083)
    a = ap.parse_args()
    voices = dict(v.split('=', 1) for v in a.voice) or {'eu': 'maider', 'es': 'laura'}
    synth = Synth(a.ahotts, voices, a.cache, lead_s=a.lead, preload=a.preload)
    for lang in voices:   # load each voice now, not on the first visitor's sentence
        t0 = time.monotonic()
        synth.voices[lang].synthesize(WARM.get(lang, 'Kaixo.'))
        print(f'{lang} voice loaded in {time.monotonic() - t0:.2f}s', flush=True)
    for w in a.warm:
        lang, text = w.split('=', 1)
        _, dt, _ = synth.synthesize(clean(text), lang)
        print(f'warm {lang} {dt:.2f}s {text!r}', flush=True)
    print(f'ahotts_server on http://{a.host}:{a.port} voices {voices}', flush=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))   # run the finally below on kill too
    try:
        ThreadingHTTPServer((a.host, a.port), make_handler(synth)).serve_forever()
    finally:
        synth.close()   # the tts processes would also exit on stdin EOF


if __name__ == '__main__':
    main()
