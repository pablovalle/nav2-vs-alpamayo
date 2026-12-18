import struct
from types import SimpleNamespace as F

import numpy as np
import pytest

from rcpt_robot_interface.livox_cloud import (PLAIN_DTYPE, PLAIN_FIELDS, ClockOffset, cloud_array, custom_msg_cdr,
                                              to_custom_points, to_plain_points)

# livox_ros_driver2 PointCloud2 layout (x y z intensity tag line timestamp), as in the iilab bags
LIVOX_FIELDS = [F(name='x', offset=0, datatype=7), F(name='y', offset=4, datatype=7), F(name='z', offset=8, datatype=7),
                F(name='intensity', offset=12, datatype=7), F(name='tag', offset=16, datatype=2),
                F(name='line', offset=17, datatype=2), F(name='timestamp', offset=18, datatype=8)]


def livox_cloud(stamps_ns):
    dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'tag', 'line', 'timestamp'],
                   'formats': ['<f4', '<f4', '<f4', '<f4', 'u1', 'u1', '<f8'],
                   'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 26})
    a = np.zeros(len(stamps_ns), dt)
    a['x'], a['y'], a['z'] = np.arange(len(a)), 1.5, -0.5
    a['intensity'], a['line'], a['timestamp'] = 300.0, 3, stamps_ns
    return cloud_array(LIVOX_FIELDS, 26, a.tobytes())


def test_livox_timestamps_become_offsets():
    base = 1_738_866_281_505_638_123
    timebase, pts, source = to_custom_points(livox_cloud([base + 5_000, base, base + 99_000_000]), header_ns=0)
    # absolute ns in a float64 (the driver's format) only resolve ~256 ns at today's epoch
    assert source == 'timestamp' and timebase == pytest.approx(base, abs=512)
    assert [int(v) for v in pts['offset_time']] == pytest.approx([5_000, 0, 99_000_000], abs=512)
    assert list(pts['x']) == [0, 1, 2] and pts['line'][0] == 3 and pts['reflectivity'][0] == 255


def test_cloud_without_time_field_gets_header_stamp():
    xyz = cloud_array(LIVOX_FIELDS[:3], 12, np.zeros(4 * 3, '<f4').tobytes())
    timebase, pts, source = to_custom_points(xyz, header_ns=42)
    assert (timebase, source) == (42, 'none') and not pts['offset_time'].any()


def test_relative_time_field_in_seconds():
    dt = np.dtype({'names': ['x', 'y', 'z', 'time'], 'formats': ['<f4'] * 4, 'offsets': [0, 4, 8, 12], 'itemsize': 16})
    a = np.zeros(2, dt)
    a['time'] = [0.0, 0.05]
    fields = [F(name=n, offset=4 * i, datatype=7) for i, n in enumerate(['x', 'y', 'z', 'time'])]
    timebase, pts, source = to_custom_points(cloud_array(fields, 16, a.tobytes()), header_ns=10**9)
    assert (timebase, source) == (10**9, 'time (s)')
    assert pts['offset_time'][1] == pytest.approx(50_000_000, abs=10)


def test_g1_utlidar_cloud():
    # /utlidar/cloud_livox_mid360 on the G1 (2026-10-28): x y z intensity f32, ring u16, time f32 in ns after stamp
    dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring', 'time'],
                   'formats': ['<f4', '<f4', '<f4', '<f4', '<u2', '<f4'],
                   'offsets': [0, 4, 8, 12, 16, 18], 'itemsize': 22})
    a = np.zeros(3, dt)
    a['ring'], a['time'] = [0, 3, 2], [5_000.0, 50_000_000.0, 100_320_000.0]
    fields = [F(name=n, offset=dt.fields[n][1], datatype={'<f4': 7, '<u2': 4}[dt.fields[n][0].str])
              for n in dt.names]
    timebase, pts, source = to_custom_points(cloud_array(fields, 22, a.tobytes()), header_ns=7 * 10**9)
    assert source == 'time (ns)' and timebase == 7 * 10**9 + 5_000
    assert list(pts['offset_time']) == [0, 49_995_000, 100_315_000]
    assert list(pts['line']) == [0, 3, 2]


def test_cdr_layout():
    pts = to_custom_points(livox_cloud([7_000_000_123, 7_000_000_200]), 0)[1]
    data = custom_msg_cdr(7_000_000_123, 'livox_frame', pts)
    assert data[:4] == b'\0\1\0\0'
    assert struct.unpack_from('<iI', data, 4) == (7, 123)
    n = struct.unpack_from('<I', data, 12)[0]
    assert data[16:16 + n] == b'livox_frame\0'
    off = 4 + ((12 + n + 7) // 8) * 8           # timebase is 8-aligned in the payload
    assert struct.unpack_from('<QIB', data, off) == (7_000_000_123, 2, 0)
    assert struct.unpack_from('<I', data, off + 16)[0] == 2
    assert len(data) == off + 20 + 2 * 20


def test_cdr_matches_ros_deserializer():
    msg_mod = pytest.importorskip('livox_ros_driver2.msg')   # only in the Containerfile image
    from rclpy.serialization import deserialize_message
    pts = to_custom_points(livox_cloud([5 * 10**9, 5 * 10**9 + 777]), 0)[1]
    m = deserialize_message(custom_msg_cdr(5 * 10**9, 'livox_frame', pts), msg_mod.CustomMsg)
    assert m.header.stamp.sec == 5 and m.timebase == 5 * 10**9 and m.point_num == 2
    assert m.points[1].offset_time == 777 and m.points[1].x == 1.0 and m.points[1].line == 3


def test_clock_offset_takes_least_delayed_sample():
    c = ClockOffset(window=3)
    assert not c.ready
    for receipt, stamp in [(1_000 + 7, 0), (2_000 + 2, 1_000), (3_000 + 30, 2_000)]:
        c.update(receipt, stamp)
    assert c.offset_ns == 1_002
    c.update(4_000 + 9, 3_000)                    # window of 3 drops the oldest sample
    assert c.offset_ns == 1_002


def test_plain_points_seconds_and_no_empty_returns():
    base = 3 * 10**9
    _, pts, _ = to_custom_points(livox_cloud([base, base + 50_000_000, base + 99_000_000]), header_ns=0)
    pts['x'][1] = pts['y'][1] = pts['z'][1] = 0.0   # a beam without a return
    plain = to_plain_points(pts)
    assert plain.dtype == PLAIN_DTYPE and len(plain) == 2
    assert plain['t'] == pytest.approx([0.0, 0.099], abs=1e-6)
    assert list(plain['x']) == [0.0, 2.0] and plain['intensity'][0] == 255
    assert [(n, o) for n, o, _ in PLAIN_FIELDS] == [('x', 0), ('y', 4), ('z', 8), ('intensity', 12), ('t', 16)]
