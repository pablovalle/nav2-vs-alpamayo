import socket
import struct

import numpy as np

from rcpt_audio_in.g1_mic import Rechunker, membership


def test_packets_become_exact_frames_in_order():
    r = Rechunker(480)
    samples = (np.arange(2560 * 3) % 30000).astype('<i2')            # three 160 ms packets
    frames = []
    for k in range(3):
        frames += r.push(samples[k * 2560:(k + 1) * 2560].tobytes())
    assert len(frames) == 2560 * 3 // 480                             # 16 frames, 0 samples left over
    assert all(len(f) == 480 for f in frames)
    np.testing.assert_allclose(np.concatenate(frames), samples.astype(np.float32) / 32768.0)


def test_odd_byte_split_across_packets():
    r = Rechunker(2)
    pcm = np.array([1000, -2000, 3000, -4000], dtype='<i2').tobytes()
    assert r.push(pcm[:3]) == []                                     # 1 sample + half of the next
    frames = r.push(pcm[3:])
    np.testing.assert_allclose(np.concatenate(frames), np.array([1000, -2000, 3000, -4000]) / 32768.0)


def test_membership_struct():
    m = membership('239.168.123.161', 'lo')
    group, addr, index = struct.unpack('4s4si', m)
    assert socket.inet_ntoa(group) == '239.168.123.161' and socket.inet_ntoa(addr) == '0.0.0.0'
    assert index == socket.if_nametoindex('lo')
    assert struct.unpack('4s4si', membership('239.168.123.161', ''))[2] == 0
