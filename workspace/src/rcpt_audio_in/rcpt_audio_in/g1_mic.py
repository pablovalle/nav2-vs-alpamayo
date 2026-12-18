"""The G1's own microphone: UDP multicast 239.168.123.161:5555, 16 kHz mono s16 little-endian, 5120 B (160 ms) per
packet, sent while the built-in voice assistant is in its wake-up mode (set with the remote; docs/g1_robot_notes.md
Audio). Received on the G1's Orin (eth0); the laptop got none through the cable on 2026-11-02.
`Rechunker` (pure, tested) turns packets into the VAD's fixed frames; `MulticastMic` is the socket thread."""
from __future__ import annotations

import socket
import struct
import threading
from typing import Callable

import numpy as np

GROUP, PORT, RATE = '239.168.123.161', 5555, 16000


class Rechunker:
    """s16le packets of any length -> float32 frames of exactly `frame_samples` (a trailing odd byte is kept)."""

    def __init__(self, frame_samples: int):
        self.n = frame_samples
        self._buf = np.zeros(0, dtype=np.float32)
        self._odd = b''

    def push(self, packet: bytes) -> list[np.ndarray]:
        data = self._odd + packet
        cut = len(data) - len(data) % 2
        self._odd = data[cut:]
        pcm = np.frombuffer(data[:cut], dtype='<i2').astype(np.float32) / 32768.0
        self._buf = np.concatenate([self._buf, pcm])
        frames = []
        while len(self._buf) >= self.n:
            frames.append(self._buf[:self.n].copy())
            self._buf = self._buf[self.n:]
        return frames


def membership(group: str, iface: str) -> bytes:
    """struct ip_mreqn for IP_ADD_MEMBERSHIP: the group on the interface named `iface` ('' = the kernel's choice)."""
    index = socket.if_nametoindex(iface) if iface else 0
    return struct.pack('4s4si', socket.inet_aton(group), socket.inet_aton('0.0.0.0'), index)


class MulticastMic:
    """Reads the multicast stream in a daemon thread and calls on_frame(float32 frame) per VAD frame."""

    def __init__(self, frame_samples: int, on_frame: Callable[[np.ndarray], None], iface: str = 'eth0',
                 group: str = GROUP, port: int = PORT):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)   # mic_monitor.py may listen too
        self._sock.bind(('', port))
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, membership(group, iface))
        self._sock.settimeout(1.0)
        self._chunks = Rechunker(frame_samples)
        self._on_frame = on_frame
        self._running = True
        self.packets = 0
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._running = False
        self._thread.join(timeout=2)
        self._sock.close()

    def _run(self):
        while self._running:
            try:
                packet = self._sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            self.packets += 1
            for frame in self._chunks.push(packet):
                self._on_frame(frame)
