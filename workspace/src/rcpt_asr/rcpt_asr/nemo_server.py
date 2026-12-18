"""HTTP server for NeMo ASR models (HiTZ es/eu, NVIDIA es/en), for the asr node's `nemo_server` backend (`make asr`).

NeMo needs its own venv (Python 3.11, ~/.local/share/venvs/nemo-asr) and ROS Humble is on 3.10, so the model runs
here and the node posts audio to it. No ROS imports; run with the venv's python:
  python src/rcpt_asr/rcpt_asr/nemo_server.py --model eu=.../stt_eu_conformer_transducer_large_v2.nemo \
      --model es=.../stt_eseu_conformer_transducer_large.nemo --port 8081
POST /transcribe?language=eu with 16 kHz mono int16 PCM as the body -> {"text", "language", "proc_time_s",
"first_text", "lid"} (first_text: the es/eu first-pass transcript when the language was detected, else ''; lid: the
evidence for a detected language, {"prev", "text_conf": lingua per language, "acoustic": AmberNet's or null, "words"},
else null).
With a language, that language's model is used (the first --model for languages without one). Without one
(`language=` empty), the language is detected: the first --model transcribes, lingua reads the transcript (es/eu/en,
lang_id.py; `prev=` is the conversation's language so far, kept when the transcript is unsure), and if the detected
language has its own model the clip is transcribed again with it (Basque -> eu v2: +~0.7 s). The es/eu model turns
English into gibberish, so `--lid ambernet` adds NeMo's AmberNet (VoxLingua107, restricted to es/eu/en), run on the
audio in a second thread during the first pass; lang_id.py combines both. Without it English is only half detected.
To give a language a better model than the first-pass one, key the first-pass model by a non-language name (the
Makefile: `--model eseu=<es/eu> --model es=<NVIDIA es> --model eu=<eu v2> --model en=<NVIDIA en>`). Transcripts are lowercased
and stripped of punctuation (the FastConformer writes both), as the NLU's training text has neither.
"""
from __future__ import annotations

import argparse
import json
import re
import time
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from lang_id import EN_MIN, EN_STRONG, pick_language   # run as a script: this file's directory is on sys.path


def load(path: str, device: str = 'cpu'):
    import torch
    if not hasattr(torch.distributed, 'is_initialized'):
        # the Jetson PyTorch build (the Orin's dustynv/nemo image) lacks torch.distributed, which NeMo 1.20's Conformer
        # encoder asks; nothing is distributed here
        torch.distributed.is_initialized = lambda: False
    import nemo.collections.asr as nemo_asr
    m = nemo_asr.models.ASRModel.restore_from(path, map_location=device)
    m.eval()
    return m


def _takes_arrays(model) -> bool:
    """NeMo >= 2 transcribes arrays; 1.x (the Orin's Jetson image has 1.20) only file paths (`paths2audio_files`)."""
    import inspect
    return 'paths2audio_files' not in inspect.signature(model.transcribe).parameters


def transcribe(model, pcm: np.ndarray) -> str:
    if _takes_arrays(model):
        out = model.transcribe([pcm], batch_size=1, verbose=False)
    else:   # a 16 kHz int16 wav in RAM (/dev/shm), removed right after
        import tempfile
        import wave
        with tempfile.NamedTemporaryFile(suffix='.wav', dir='/dev/shm') as f:
            with wave.open(f.name, 'wb') as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(16000)
                w.writeframes((np.clip(pcm, -1, 1) * 32767).astype('<i2').tobytes())
            out = model.transcribe([f.name], batch_size=1, verbose=False)
    hyp = out[0] if not isinstance(out, tuple) else out[0]
    hyp = hyp[0] if isinstance(hyp, list) else hyp
    return getattr(hyp, 'text', hyp)


class AmberNet:
    """NeMo langid_ambernet: probabilities over es/eu/en only (its open-set top-1 over 107 languages often says
    Galician or Latin for Spanish; eval/lid_bench.py)."""
    LANGS = ('es', 'eu', 'en')

    def __init__(self):
        import nemo.collections.asr as nemo_asr
        self.m = nemo_asr.models.EncDecSpeakerLabelModel.from_pretrained('langid_ambernet', map_location='cpu')
        self.m.eval()
        labels = list(self.m.cfg.train_ds.labels)
        self.idx = [labels.index(l) for l in self.LANGS]

    def __call__(self, pcm: np.ndarray) -> dict[str, float]:
        import torch
        with torch.no_grad():
            x = torch.from_numpy(pcm).unsqueeze(0)
            logits, _ = self.m.forward(input_signal=x, input_signal_length=torch.tensor([x.shape[1]]))
        return dict(zip(self.LANGS, torch.softmax(logits[0][self.idx], 0).tolist()))


def tidy(text: str) -> str:
    """Lowercase, drop punctuation but keep the dot in room numbers: 'Sí. ¿La 2.14?' -> 'sí la 2.14'."""
    text = re.sub(r'(?<!\d)\.|\.(?!\d)', ' ', text.lower())
    return ' '.join(re.sub(r'[^\w\s.\'-]', ' ', text).split())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', action='append', required=True, metavar='LANG=PATH',
                    help='.nemo file for a language; repeatable, the first one is the fallback')
    ap.add_argument('--lid', choices=('none', 'ambernet'), default='none',
                    help='acoustic language ID next to the transcript-based one (needed for English)')
    ap.add_argument('--en-min', type=float, default=EN_MIN,
                    help='AmberNet English probability that switches to English (lang_id.py; lower for accented English)')
    ap.add_argument('--en-strong', type=float, default=EN_STRONG,
                    help='AmberNet English probability that also overrules a confident es/eu transcript')
    ap.add_argument('--device', default='cpu', help='cpu | cuda (the G1\'s Orin: scripts/orin.sh asr)')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8081)
    a = ap.parse_args()

    models, by_path = {}, {}
    for spec in a.model:
        lang, path = spec.split('=', 1)
        if path not in by_path:   # one model may serve several languages
            print(f'loading {path}', flush=True)
            by_path[path] = load(path, a.device)
            transcribe(by_path[path], np.zeros(16000, dtype=np.float32))   # warm-up: the first call is slow
        models[lang] = by_path[path]
    fallback = models[a.model[0].split('=', 1)[0]]
    from lingua import Language, LanguageDetectorBuilder
    lingua_langs = {Language.SPANISH: 'es', Language.BASQUE: 'eu', Language.ENGLISH: 'en'}
    detector = LanguageDetectorBuilder.from_languages(*lingua_langs).build()
    lid = None
    if a.lid == 'ambernet':
        print('loading langid_ambernet', flush=True)
        lid = AmberNet()
        lid(np.zeros(16000, dtype=np.float32))
    pool = ThreadPoolExecutor(1)

    def detect(pcm: np.ndarray, prev: str) -> tuple[str, str, str, dict]:
        acoustic = pool.submit(lid, pcm) if lid else None
        text = first = transcribe(fallback, pcm)
        conf = {lingua_langs[c.language]: c.value for c in detector.compute_language_confidence_values(text)}
        probs = acoustic.result() if acoustic else None
        lang = pick_language(conf, prev, probs, n_words=len(text.split()), en_min=a.en_min, en_strong=a.en_strong)
        if models.get(lang, fallback) is not fallback:
            text = transcribe(models[lang], pcm)
        top = max(conf, key=conf.get) if conf else '-'
        print(f'{lang or "?"} (prev {prev or "-"}, text {top} {conf.get(top, 0):.2f}'
              + (f', en {probs["en"]:.2f}' if probs else '') + f'): {text!r}', flush=True)
        lid_info = {'prev': prev, 'text_conf': {k: round(float(v), 3) for k, v in conf.items()},
                    'acoustic': {k: round(float(v), 3) for k, v in probs.items()} if probs else None,
                    'words': len(first.split())}
        return text, lang, first, lid_info

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            url = urlparse(self.path)
            if url.path != '/transcribe':
                return self.send_error(404)
            query = parse_qs(url.query)
            lang, prev = query.get('language', [''])[0], query.get('prev', [''])[0]
            body = self.rfile.read(int(self.headers.get('Content-Length', 0)))
            pcm = np.frombuffer(body, dtype=np.int16).astype(np.float32) / 32768.0
            t0 = time.monotonic()
            first, lid_info = '', None
            if not len(pcm):
                text = ''
            elif lang:
                text = transcribe(models.get(lang, fallback), pcm)
            else:
                text, lang, first, lid_info = detect(pcm, prev)
            reply = json.dumps({'text': tidy(text), 'language': lang, 'first_text': tidy(first),
                                'proc_time_s': time.monotonic() - t0, 'lid': lid_info}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(reply)))
            self.end_headers()
            self.wfile.write(reply)

        def log_message(self, fmt, *args):
            pass

    print(f'asr server on http://{a.host}:{a.port} (languages: {", ".join(models)}; lid: {a.lid}'
          + (f', en >= {a.en_min}, overrules text at {a.en_strong}' if lid else '') + ')', flush=True)
    # Single-threaded on purpose: one utterance at a time, no model is shared between threads (AmberNet runs in the
    # pool, the ASR models in this thread).
    HTTPServer((a.host, a.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
