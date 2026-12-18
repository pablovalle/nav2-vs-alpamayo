"""Energy-based VAD + utterance segmenter. A placeholder to swap for Silero VAD (onnxruntime) later;
keep the Segmenter interface (float32 frames in, finished utterance out) so the node does not change.

Energy is measured above `highpass_hz` only (the utterance itself is not filtered): room rumble and fans sit
below it (on this laptop's mic, 76 % of the background energy was under 150 Hz), speech mostly above.
A frame is voiced when that RMS is at least max(threshold, noise_ratio * noise floor), the floor being the
`floor_percentile` of the last `floor_window_s` of frames, so steady background above `threshold` (a fan, a cafeteria)
does not hold the segmenter in speech until max_utterance_s. The window is long enough that one sentence does not
lift it. noise_ratio=0 turns it off."""
from __future__ import annotations

from collections import deque

import numpy as np


class Segmenter:
    def __init__(self, sample_rate=16000, frame_ms=30, threshold=0.015, start_ms=90,
                 end_silence_ms=700, preroll_ms=300, max_utterance_s=15.0, noise_ratio=3.0, floor_window_s=10.0,
                 floor_percentile=20.0, highpass_hz=150.0):
        self.sample_rate = sample_rate
        self.frame_samples = sample_rate * frame_ms // 1000
        self.threshold = threshold
        self.noise_ratio = noise_ratio
        self.floor_percentile = floor_percentile
        self._history: deque[float] = deque(maxlen=max(1, int(floor_window_s * 1000 // frame_ms)))
        self._window = np.hanning(self.frame_samples)
        freqs = np.fft.rfftfreq(self.frame_samples, 1 / sample_rate)
        self._band = freqs >= highpass_hz
        # Parseval for a windowed one-sided spectrum: RMS^2 ~ 2 * sum |X|^2 / (N^2 * mean(w^2))
        self._scale = 2.0 / (self.frame_samples ** 2 * float(np.mean(np.square(self._window))))
        self.start_frames = max(1, start_ms // frame_ms)
        self.end_frames = max(1, end_silence_ms // frame_ms)
        self.max_frames = int(max_utterance_s * 1000 // frame_ms)
        self._preroll = deque(maxlen=max(1, preroll_ms // frame_ms) + self.start_frames)
        self.reset()

    def reset(self):
        self._preroll.clear()
        self._buf: list[np.ndarray] = []
        self._in_speech = False
        self._voiced_run = 0
        self._silence_run = 0

    @property
    def in_speech(self) -> bool:
        return self._in_speech

    @property
    def buffered_s(self) -> float:
        """Seconds of audio in the open segment (0 outside one)."""
        return len(self._buf) * self.frame_samples / self.sample_rate

    @property
    def end_silence_s(self) -> float:
        return self.end_frames * self.frame_samples / self.sample_rate

    @property
    def noise_floor(self) -> float:
        return float(np.percentile(self._history, self.floor_percentile)) if self._history else 0.0

    def band_rms(self, frame: np.ndarray) -> float:
        spectrum = np.fft.rfft(frame * self._window)
        return float(np.sqrt(self._scale * np.sum(np.square(np.abs(spectrum[self._band])))))

    def process(self, frame: np.ndarray) -> np.ndarray | None:
        """Feed one frame of float32 mono audio in [-1, 1]. Returns the utterance when it just ended."""
        rms = self.band_rms(frame)
        self._history.append(rms)
        voiced = rms >= max(self.threshold, self.noise_ratio * self.noise_floor)
        if not self._in_speech:
            self._preroll.append(frame)
            self._voiced_run = self._voiced_run + 1 if voiced else 0
            if self._voiced_run >= self.start_frames:
                self._in_speech = True
                self._buf = list(self._preroll)
                self._silence_run = 0
            return None
        self._buf.append(frame)
        self._silence_run = 0 if voiced else self._silence_run + 1
        if self._silence_run >= self.end_frames or len(self._buf) >= self.max_frames:
            utterance = np.concatenate(self._buf)
            self.reset()
            return utterance
        return None
