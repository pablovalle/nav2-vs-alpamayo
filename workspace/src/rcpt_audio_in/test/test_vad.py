import numpy as np

from rcpt_audio_in.vad import Segmenter

SR = 16000


def feed(seg, audio):
    out = []
    n = seg.frame_samples
    for i in range(0, len(audio) - n + 1, n):
        r = seg.process(audio[i:i + n].astype(np.float32))
        if r is not None:
            out.append(r)
    return out


def tone(seconds, amp=0.1):
    t = np.arange(int(seconds * SR)) / SR
    return amp * np.sin(2 * np.pi * 220 * t)


def test_one_utterance_is_cut_out():
    seg = Segmenter(SR)
    audio = np.concatenate([np.zeros(SR // 2), tone(1.0), np.zeros(SR)])
    out = feed(seg, audio)
    assert len(out) == 1
    assert 1.0 < len(out[0]) / SR < 2.3   # speech + pre-roll + trailing silence window


def test_silence_yields_nothing():
    assert feed(Segmenter(SR), np.zeros(SR * 3)) == []


def test_short_pause_does_not_split():
    seg = Segmenter(SR, end_silence_ms=700)
    audio = np.concatenate([tone(0.5), np.zeros(int(0.3 * SR)), tone(0.5), np.zeros(SR)])
    assert len(feed(seg, audio)) == 1


def test_steady_noise_above_threshold_still_ends_utterances():
    rng = np.random.default_rng(0)
    seg = Segmenter(SR, threshold=0.015)
    noise = lambda s: 0.03 * rng.standard_normal(int(s * SR))   # rms 0.03: always "voiced" with a fixed threshold
    audio = np.concatenate([noise(2.0), noise(1.0) + tone(1.0, amp=0.3), noise(2.0)])
    out = feed(seg, audio)
    assert len(out) == 1
    assert 1.0 < len(out[0]) / SR < 2.3
    assert Segmenter(SR, threshold=0.015, noise_ratio=0).process(noise(0.03)[:480].astype(np.float32)) is None


def test_low_hum_is_not_speech():
    t = np.arange(4 * SR) / SR
    hum = 0.2 * np.sin(2 * np.pi * 80 * t)   # rms 0.14, far above the threshold, but below the high-pass
    assert feed(Segmenter(SR), hum) == []
    assert len(feed(Segmenter(SR), np.concatenate([hum[:SR], hum[SR:2 * SR] + tone(1.0), hum[2 * SR:]]))) == 1


def test_band_rms_matches_plain_rms_above_the_cutoff():
    seg = Segmenter(SR)
    frame = tone(0.03, amp=0.1)[:seg.frame_samples]
    assert abs(seg.band_rms(frame) - 0.1 / np.sqrt(2)) < 0.01


def test_silent_start_does_not_pin_the_noise_floor():
    # A stream that opens with digital zeros, then a noisy room: the floor must follow the room, not stay at 0.
    rng = np.random.default_rng(1)
    noise = lambda s: 0.03 * rng.standard_normal(int(s * SR))
    audio = np.concatenate([np.zeros(SR // 10), noise(4.0), noise(1.0) + tone(1.0, amp=0.3), noise(2.0)])
    out = feed(Segmenter(SR), audio)
    # The noise onset itself may be cut once (~1 s, until the floor history fills); after that only the tone.
    assert len(out) <= 2 and all(len(u) / SR < 2.3 for u in out)
    assert 1.0 < len(out[-1]) / SR
