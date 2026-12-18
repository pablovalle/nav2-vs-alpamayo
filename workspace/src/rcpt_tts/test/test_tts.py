import io
import os
import stat
import subprocess
import sys
import wave

import pytest

from rcpt_tts.ahotts_server import Synth, clean, pad_start, sentences
from rcpt_tts.node import apply_gain, decode_wav, resample


def _wav(rate=22050, n=100, channels=1) -> bytes:
    buf = io.BytesIO()
    with wave.open(buf, 'wb') as w:
        w.setnchannels(channels)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(b'\x01\x00' * n * channels)
    return buf.getvalue()


def test_decode_wav_mono_and_stereo():
    pcm, rate = decode_wav(_wav())
    assert rate == 22050 and len(pcm) == 100 and pcm[0] == 1
    pcm, _ = decode_wav(_wav(channels=2))
    assert len(pcm) == 100


def test_resample_to_16k():
    import numpy as np
    pcm = (np.sin(np.arange(22050) / 22050 * 2 * np.pi * 200) * 10000).astype(np.int16)
    out = resample(pcm, 22050, 16000)
    assert out.dtype == np.int16 and len(out) == 16000
    assert abs(int(out[20]) - int(10000 * np.sin(20 / 16000 * 2 * np.pi * 200))) < 50
    assert resample(pcm, 16000, 16000) is pcm


def test_clean_one_line():
    assert clean('  Kaixo,\nrobota\tnaiz. ') == 'Kaixo, robota naiz.'
    assert clean('Esan "jarraitu" \u00absigue\u00bb') == 'Esan jarraitu sigue'


def test_sentences_one_per_line_closed():
    assert sentences('Kaixo, Robot naiz. Zer moduz') == ['Kaixo, Robot naiz.', 'Zer moduz.']
    assert sentences('Iristeko: 16 metro ibili; ondoren 2.14 gela.') == ['Iristeko:', '16 metro ibili;', 'ondoren 2.14 gela.']
    assert sentences('¿Dónde? «Aquí.» ...') == ['¿Dónde?', '«Aquí.»']
    assert sentences(' ... ') == []


def test_pad_start():
    pcm, rate = decode_wav(pad_start(_wav(n=100), 0.01))
    assert rate == 22050 and len(pcm) == 100 + 220 and pcm[0] == 0 and pcm[-1] == 1


SHIM = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'scripts', 'tts_unbuf.c')


@pytest.fixture
def fake_ahotts(tmp_path):
    """An aHoTTS tree whose `tts` behaves like the real one: reads stdin line by line, appends 100 samples per line
    to its output wav (header rate 8000 while running, the real 22050 only at exit), logs each line (as bytes) and its
    arguments. LD_PRELOAD must name a real library, so the fixture builds the shim (skips without a C compiler)."""
    root = tmp_path / 'aHoTTS'
    (root / 'ahotts' / 'voices' / 'eu' / 'maider').mkdir(parents=True)
    (root / 'ahotts' / 'voices' / 'eu' / 'maider' / 'vits.onnx').write_bytes(b'x')
    tts = root / 'ahotts' / 'tts'
    tts.write_text(f'#!{sys.executable}\n'
                   'import sys, struct\n'
                   'def header(rate):\n'
                   '    return (b"RIFF" + struct.pack("<I", 36) + b"WAVEfmt " + struct.pack("<IHHIIHH", 16, 1, 1, rate,'
                   ' 2 * rate, 2, 16) + b"data" + struct.pack("<I", 0))\n'
                   'out = open(sys.argv[-1], "wb", buffering=0)\n'
                   'out.write(header(8000))\n'
                   'log = open("calls", "ab", buffering=0)\n'
                   'log.write(" ".join(sys.argv[1:]).encode() + b"\\n")\n'
                   'for line in sys.stdin.buffer:\n'
                   '    log.write(line)\n'
                   '    if line.strip() == b"FAIL.": sys.exit(3)\n'
                   '    if line.strip() == b"Silent.": continue\n'
                   '    out.write(struct.pack("<h", 1) * 100)\n'
                   'out.seek(0); out.write(header(22050))\n')
    tts.chmod(tts.stat().st_mode | stat.S_IEXEC)
    shim = root / 'unbuf.so'
    if subprocess.run(['cc', '-shared', '-fPIC', '-o', str(shim), SHIM, '-ldl']).returncode != 0:
        pytest.skip('no C compiler for the unbuf.so shim')
    return root


def test_synth_keeps_one_process_and_caches(fake_ahotts):
    s = Synth(str(fake_ahotts), {'eu': 'maider'}, cache_size=1)
    try:
        wav, _, cached = s.synthesize('Kaixo, ñandú', 'eu')
        pcm, rate = decode_wav(wav)
        assert not cached and rate == 22050   # from the one-shot probe, not the running header's 8000
        assert len(pcm) == 100 + int(0.25 * 22050) and pcm[-1] == 1
        assert s.synthesize('Kaixo, ñandú', 'eu')[2]
        wav, _, _ = s.synthesize('Agur', 'eu')
        assert len(decode_wav(wav)[0]) == 100 + int(0.25 * 22050)   # only this line's audio
        calls = (fake_ahotts / 'calls').read_bytes().split(b'\n')
        assert sum(c.startswith(b'-Lang=eu -Method=Vits') for c in calls) == 2   # the probe + one long-lived process
        assert 'Kaixo, ñandú.'.encode('iso-8859-1') in calls   # Latin-1 for eu, closed with a full stop
        assert not s.synthesize('Kaixo, ñandú', 'eu')[2]   # cache_size 1 dropped it
        wav, _, _ = s.synthesize('Bai. Ez: hiru', 'eu')   # one line per sentence, each closed
        assert len(decode_wav(wav)[0]) == 300 + int(0.25 * 22050)
        assert [b'Bai.', b'Ez:', b'hiru.'] == (fake_ahotts / 'calls').read_bytes().split(b'\n')[-4:-1]
    finally:
        s.close()


def test_synth_errors(fake_ahotts):
    with pytest.raises(SystemExit):
        Synth(str(fake_ahotts), {'es': 'laura'}, cache_size=1)
    s = Synth(str(fake_ahotts), {'eu': 'maider'}, cache_size=4, timeout_s=10)
    try:
        with pytest.raises(RuntimeError, match='nothing to say'):
            s.synthesize('...', 'eu')
        with pytest.raises(RuntimeError, match='no audio'):
            s.synthesize('Silent', 'eu')
        with pytest.raises(RuntimeError, match='exited'):
            s.synthesize('FAIL', 'eu')
        assert len(decode_wav(s.synthesize('Kaixo', 'eu')[0])[0]) > 100   # restarted
    finally:
        s.close()


class FakePiperVoice:
    """Writes 100 samples per call, like PiperVoice.synthesize_wav does into an open wave file."""

    def __init__(self):
        self.calls = []

    def synthesize_wav(self, text, wav_file, syn_config=None):
        self.calls.append((text, syn_config))
        wav_file.setnchannels(1)
        wav_file.setsampwidth(2)
        wav_file.setframerate(22050)
        wav_file.writeframes(b'\x01\x00' * 100)


def test_piper_synth_loads_once_caches_and_pads():
    from rcpt_tts.piper_server import PiperSynth
    voice = FakePiperVoice()
    loaded = []
    s = PiperSynth({'eu': 'maider.onnx', 'es': 'sharvard.onnx:F'}, cache_size=1, lead_s=0.01,
                   loader=lambda spec: loaded.append(spec) or (voice, spec))
    assert loaded == ['maider.onnx', 'sharvard.onnx:F']
    wav, _, cached = s.synthesize('Kaixo.', 'eu')
    pcm, rate = decode_wav(wav)
    assert not cached and rate == 22050 and len(pcm) == 100 + 220 and pcm[0] == 0 and pcm[-1] == 1
    assert s.synthesize('Kaixo.', 'eu')[2]
    s.synthesize('Hola.', 'es')   # cache_size 1 drops Kaixo
    assert voice.calls == [('Kaixo.', 'maider.onnx'), ('Hola.', 'sharvard.onnx:F')]
    assert not s.synthesize('Kaixo.', 'eu')[2]


def test_read_pcm_stream_keeps_odd_bytes_for_the_next_piece():
    from rcpt_tts.node import read_pcm_stream

    class Body:
        def __init__(self, parts):
            self.parts = list(parts)

        def read(self, n):
            return self.parts.pop(0) if self.parts else b''

    import numpy as np
    pcm = np.arange(5, dtype='<i2').tobytes()   # 10 bytes, delivered as 3 + 7
    out = list(read_pcm_stream(Body([pcm[:3], pcm[3:]]), 16000))
    assert [list(c) for c in out] == [[0], [1, 2, 3, 4]]


class FakeAudioClient:
    def __init__(self):
        self.calls = []

    def PlayStream(self, app, stream_id, data):
        self.calls.append(('play', len(data)))
        return 0, None

    def PlayStop(self, app):
        self.calls.append(('stop',))


def test_g1_speaker_sends_pieces_resampled_and_stops():
    import numpy as np
    from rcpt_tts.node import G1Speaker
    sp = G1Speaker.__new__(G1Speaker)
    sp.client = FakeAudioClient()
    sp.PIECE_S, sp.AHEAD_S = 0.05, 1.0
    chunks = [np.ones(2400, dtype=np.int16)] * 2   # 2 x 0.1 s at 24 kHz -> 0.2 s at 16 kHz = 4 pieces of 0.05 s
    sp.play_stream(iter(chunks), 24000, interrupted=lambda: False)
    assert sp.client.calls == [('play', 1600)] * 4 + [('stop',)]
    sp.client = FakeAudioClient()
    sp.play_stream(iter(chunks), 24000, interrupted=lambda: True)
    assert sp.client.calls == [('stop',)]


class FakePocketRuntime:
    sample_rate = 24000

    def __init__(self):
        self.texts = []

    def stream(self, text, voice):
        import numpy as np
        self.texts.append(text)
        yield np.full(100, 0.5, dtype=np.float32)
        yield np.full(100, -0.5, dtype=np.float32)


def test_pocket_synth_spells_numbers_streams_and_caches():
    from rcpt_tts.pocket_server import PocketSynth
    rt = FakePocketRuntime()
    s = PocketSynth(runtimes={'es': (rt, 'lola')}, cache_size=4, lead_s=0.01)
    parts = list(s.stream('Camina "16" metros', 'es'))
    assert rt.texts == ['Camina dieciséis metros']
    assert [len(p) for p in parts] == [680, 200]   # lead silence (240 samples) with the first chunk, then the second
    wav, _, cached = s.synthesize('Camina "16" metros', 'es')
    pcm, rate = decode_wav(wav)
    assert cached and rate == 24000 and len(pcm) == 440 and pcm[240] == 16383 and pcm[-1] == -16383
    assert rt.texts == ['Camina dieciséis metros']   # the second time came from the cache


def test_apply_gain_scales_quiet_audio_and_soft_limits_peaks():
    import numpy as np
    pcm = np.array([0, 1000, -1000, 16000, -32768, 32767], dtype=np.int16)
    assert apply_gain(pcm, 1.0) is pcm
    out = apply_gain(pcm, 2.0)
    assert out.dtype == np.int16
    assert out[0] == 0 and abs(out[1] - 2000) <= 1 and abs(out[2] + 2000) <= 1   # below the knee: plain x2
    assert 26214 < out[3] < 32767 and out[4] >= -32768 and out[5] <= 32767        # above it: limited, no wrap-around
    assert out[3] < out[5] and -out[4] > out[3]                                    # still monotonic
