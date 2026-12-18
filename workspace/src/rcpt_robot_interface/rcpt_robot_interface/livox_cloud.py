"""Pure logic (numpy only) shared by the G1 LiDAR relay, eval/lio/convert_bag.py and eval/lio/to_pc2_bag.py:
a Livox PointCloud2 -> the CDR bytes of a `livox_ros_driver2/msg/CustomMsg`, the input FAST-LIO's Livox path needs
(per-point offset_time for de-skewing, line), or -> a plain PointCloud2 with per-point `t` in seconds (RKO-LIO, GLIM),
plus a clock-offset estimator for the G1, whose clock runs ~17 min off the PC's (g1_control's lidar_navi README)."""
from __future__ import annotations

import struct
from collections import deque

import numpy as np

# One CustomPoint in CDR: 19 bytes of fields, padded to 20 so the next point's uint32 stays 4-aligned.
POINT_DTYPE = np.dtype({'names': ['offset_time', 'x', 'y', 'z', 'reflectivity', 'tag', 'line'],
                        'formats': ['<u4', '<f4', '<f4', '<f4', 'u1', 'u1', 'u1'],
                        'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 20})
PC2_TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
# Plain cloud for RKO-LIO/GLIM: float32 x y z intensity + t (seconds after the header stamp = the scan's first point).
PLAIN_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('t', '<f4')])
PLAIN_FIELDS = [(name, PLAIN_DTYPE.fields[name][1], 7) for name in PLAIN_DTYPE.names]   # (name, offset, FLOAT32)


def cloud_array(fields, point_step: int, data: bytes) -> np.ndarray:
    """Structured array view of PointCloud2 data; `fields` are objects with name, offset, datatype."""
    dt = np.dtype({'names': [f.name for f in fields], 'formats': [PC2_TYPES[f.datatype] for f in fields],
                   'offsets': [f.offset for f in fields], 'itemsize': point_step})
    return np.frombuffer(data, dt)


def to_custom_points(cloud: np.ndarray, header_ns: int) -> tuple[int, np.ndarray, str]:
    """(timebase ns, CustomPoint array, time source) for a structured cloud. Per-point time is taken from, in order:
    `timestamp` (livox_ros_driver2 PointCloud2: absolute ns as float64), `offset_time` (ns after the header stamp),
    `time` (after the header stamp, Velodyne style; the G1's /utlidar cloud has it in ns as float32, other drivers in
    s: the unit is told apart by the scan length, < 1 s). Without any, every point gets the header stamp ('none'),
    and FAST-LIO cannot de-skew the scan. The line comes from `line` (Livox) or `ring` (G1, Velodyne style)."""
    names = cloud.dtype.names
    if 'timestamp' in names:
        stamps, source = cloud['timestamp'].astype(np.float64), 'timestamp'
    elif 'offset_time' in names:
        stamps, source = header_ns + cloud['offset_time'].astype(np.float64), 'offset_time'
    elif 'time' in names:
        t = cloud['time'].astype(np.float64)
        span = float(t.max() - t.min()) if len(t) else 0.0
        scale, unit = (1.0, 'ns') if span > 1e3 else (1e3, 'us') if span > 1.0 else (1e9, 's')
        stamps, source = header_ns + t * scale, f'time ({unit})'
    else:
        stamps, source = np.full(len(cloud), float(header_ns)), 'none'
    timebase = int(stamps.min()) if len(cloud) else header_ns
    pts = np.zeros(len(cloud), POINT_DTYPE)
    pts['offset_time'] = np.clip(stamps - timebase, 0, None).astype(np.uint32)
    for k in ('x', 'y', 'z'):
        pts[k] = cloud[k]
    if 'tag' in names:
        pts['tag'] = cloud['tag']
    line = 'line' if 'line' in names else 'ring' if 'ring' in names else None
    if line:
        pts['line'] = cloud[line]
    intensity = 'intensity' if 'intensity' in names else 'reflectivity' if 'reflectivity' in names else None
    if intensity:
        pts['reflectivity'] = np.clip(cloud[intensity], 0, 255).astype(np.uint8)
    return timebase, pts, source


def to_plain_points(pts: np.ndarray) -> np.ndarray:
    """CustomPoint array (from to_custom_points) -> PLAIN_DTYPE, without NaN or all-zero (no return) points."""
    out = np.zeros(len(pts), PLAIN_DTYPE)
    for k in ('x', 'y', 'z'):
        out[k] = pts[k]
    out['intensity'] = pts['reflectivity']
    out['t'] = pts['offset_time'] * 1e-9
    keep = np.isfinite(out['x']) & ((out['x'] != 0) | (out['y'] != 0) | (out['z'] != 0))
    return out[keep]


def custom_msg_cdr(timebase_ns: int, frame_id: str, points: np.ndarray) -> bytes:
    """Little-endian CDR for livox_ros_driver2/CustomMsg with header.stamp = timebase (as the Livox driver does).
    Alignment counts from after the 4-byte encapsulation header."""
    body = bytearray(struct.pack('<iI', timebase_ns // 10**9, timebase_ns % 10**9))
    frame = frame_id.encode() + b'\0'
    body += struct.pack('<I', len(frame)) + frame
    body += b'\0' * (-len(body) % 8)
    body += struct.pack('<QIB3s', timebase_ns, len(points), 0, b'\0\0\0')
    body += struct.pack('<I', len(points))   # already 4-aligned: 8k + 8 + 4 + 1 + 3 bytes
    return b'\0\1\0\0' + bytes(body) + points.tobytes()


class ClockOffset:
    """Estimates pc_clock - robot_clock from (receipt time, message stamp) pairs: the minimum over a sliding window,
    since transport only ever adds delay. Applying one offset to both LiDAR and IMU keeps their relative timing,
    which FAST-LIO depends on (re-stamping each message with its receipt time would add jitter between them)."""

    def __init__(self, window: int = 2000):
        self._samples = deque(maxlen=window)

    def update(self, receipt_ns: int, stamp_ns: int) -> None:
        self._samples.append(receipt_ns - stamp_ns)

    @property
    def ready(self) -> bool:
        return bool(self._samples)

    @property
    def offset_ns(self) -> int:
        return min(self._samples)
