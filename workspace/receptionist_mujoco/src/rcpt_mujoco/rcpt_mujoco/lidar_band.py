"""The G1's /scan as the robot makes it: the head MID-360's cloud cut to a height band and projected onto the floor.

On the robot (receptionist `lio.launch.py`, `config/lio.yaml` cloud_to_scan): the MID-360 sits 1.30 m up, upside down,
so its 59 deg vertical field of view runs from 7 deg above the horizon to 52 deg below; pointcloud_to_laserscan keeps the
points 0.25-1.4 m above the floor and takes the nearest per 0.0087 rad beam (723 beams), 0.4-20 m, no return = inf.
So it sees whatever is in the band at any height (a table top, a torso), nothing below 0.25 m, and near the robot
only what the lowest rays reach (at 0.5 m nothing below ~0.66 m).

The MID-360's non-repetitive pattern puts different points in each beam every scan, so where an object only partly
fills the band the beam's range flickers. Here each beam casts one ray per elevation stratum per scan, at a random
elevation inside it and a random azimuth inside the beam: 11 strata, 5 deg wide below -12 deg (near and low things),
wider above (walls far away). The real sensor has ~28 points per beam and scan, so thin features (a table edge, the
top of a low box close by) are hit less often here: about a quarter to a half of the scans. Each stratum is cast with
its own cutoff (where its shallowest ray leaves the band), in a pool of threads (MuJoCo's ray casting releases the GIL):
~18 ms per scan on the 4156-geom survey scene on this laptop, ~42 ms in one thread (the old single plane: 8 ms).

Measured on the robot (`eval/g1/scan_stats.py`, run_20261116-115351, `eval/results/g1_scan_stats_20261116.json`):
10 Hz; published 0.07 s after its stamp (p90 0.12 s); range noise std ~1 cm below 2 m, 1.3 cm at 2-5 m, 3 cm at 5-10 m,
4 cm beyond; a beam that returned misses in the next scan 2 % of the time (misses that persist are geometry: glass,
openings, which the scene's geometry gives).

Not modelled: the 2.8 deg mount tilt, de-skewing while moving, the floor sitting ~9 cm low in the de-skewed cloud, self
hits (the 0.4 m minimum drops them on the robot too), glass and black surfaces.
"""
from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import random

import numpy as np


@dataclass(frozen=True)
class BandParams:
    height_m: float = 1.297                  # LiDAR above the floor (lio.yaml)
    min_height_m: float = 0.25               # the band kept by cloud_to_scan
    max_height_m: float = 1.4
    angle_min: float = -3.14159
    angle_max: float = 3.14159
    angle_increment: float = 0.0087
    range_min: float = 0.4
    range_max: float = 20.0
    # Elevation strata in degrees (negative = below the horizon), one ray per stratum per beam and scan. Lower ones see
    # near and low things, the top ones keep far walls in the band (at 20 m only -3..+0.3 deg is).
    strata_deg: tuple[tuple[float, float], ...] = tuple((a, a + 5.0) for a in range(-52, -12, 5)) + (
        (-12.0, -6.0), (-6.0, -2.0), (-2.0, 7.0))
    noise_std_m: float = 0.006               # range noise std = noise_std_m + noise_per_m * range
    noise_per_m: float = 0.0025
    dropout: float = 0.02                    # chance that a beam with a return has none this scan
    latency_s: float = 0.05                  # publish delay = latency_s + exponential(latency_jitter_s)
    latency_jitter_s: float = 0.025          # median 0.067 s, p90 0.11 s (robot: 0.069, 0.12)

    @property
    def beams(self) -> int:
        return math.ceil((self.angle_max - self.angle_min) / self.angle_increment)


class BandLidar:
    """`raycast(origin, directions, hit_ids, distances, max_range)` is MujocoWorld.raycast: distances < 0 = no hit."""

    def __init__(self, raycast, params: BandParams | None = None, rng: random.Random | None = None, threads: int = 4):
        self.p = p = params or BandParams()
        self.raycast = raycast
        self.np_rng = np.random.default_rng((rng or random.Random(2)).getrandbits(32))
        self.beams = p.beams
        self.azimuths = p.angle_min + np.arange(self.beams) * p.angle_increment
        strata = np.radians(np.array(p.strata_deg))
        self.low, self.span = strata[:, 0], strata[:, 1] - strata[:, 0]
        n = self.beams
        self.directions = np.zeros((len(strata), n, 3))
        self.hit_ids = np.empty((len(strata), n), dtype=np.int32)
        self.distances = np.empty((len(strata), n))
        self.cutoffs = [self._cutoff(lo, hi) for lo, hi in p.strata_deg]
        self.pool = ThreadPoolExecutor(threads, thread_name_prefix='lidar') if threads > 1 else None

    def _cutoff(self, lo: float, hi: float) -> float:
        """Length beyond which no ray of the stratum can give a beam: below the band, above it, or past range_max."""
        p = self.p
        lo, hi = math.radians(lo), math.radians(hi)
        if hi < 0:
            return min((p.height_m - p.min_height_m) / math.sin(-hi), p.range_max / math.cos(hi))
        if lo > 0:
            return min((p.max_height_m - p.height_m) / math.sin(lo), p.range_max / math.cos(lo))
        return p.range_max / math.cos(max(-lo, hi))

    def scan(self, x: float, y: float, yaw: float) -> np.ndarray:
        p, rng = self.p, self.np_rng
        k = len(self.low)
        elevation = self.low[None, :] + self.span[None, :] * rng.random((self.beams, k))
        azimuth = (self.azimuths[:, None] + yaw
                   + (rng.random((self.beams, k)) - 0.5) * p.angle_increment)
        ce = np.cos(elevation)
        origin = np.array([x, y, p.height_m])
        self.directions[:, :, 0] = (ce * np.cos(azimuth)).T
        self.directions[:, :, 1] = (ce * np.sin(azimuth)).T
        self.directions[:, :, 2] = np.sin(elevation).T

        def cast(j):
            self.raycast(origin, self.directions[j], self.hit_ids[j], self.distances[j], self.cutoffs[j])

        if self.pool:
            list(self.pool.map(cast, range(k)))
        else:
            for j in range(k):
                cast(j)
        d = self.distances.T
        z = p.height_m + d * np.sin(elevation)
        horizontal = d * ce
        ok = (d >= 0) & (z >= p.min_height_m) & (z <= p.max_height_m) & (horizontal >= p.range_min)
        ranges = np.where(ok, horizontal, np.inf).min(axis=1)
        hit = np.isfinite(ranges)
        ranges[hit] += rng.normal(0.0, 1.0, hit.sum()) * (p.noise_std_m + p.noise_per_m * ranges[hit])
        ranges[hit & (rng.random(self.beams) < p.dropout)] = np.inf
        ranges[(ranges < p.range_min) | (ranges > p.range_max)] = np.inf
        return ranges


class DelayLine:
    """Holds each scan until its publish time; publish order stays the stamp order."""

    def __init__(self, params: BandParams | None = None, rng: random.Random | None = None):
        self.p = params or BandParams()
        self.rng = rng or random.Random(3)
        self.queue: deque[tuple[float, float, object]] = deque()   # (publish at, stamp, payload)

    def push(self, stamp: float, payload) -> None:
        at = stamp + self.p.latency_s + self.rng.expovariate(1.0 / self.p.latency_jitter_s)
        if self.queue:
            at = max(at, self.queue[-1][0])
        self.queue.append((at, stamp, payload))

    def due(self, now: float):
        while self.queue and self.queue[0][0] <= now + 1e-9:
            _, stamp, payload = self.queue.popleft()
            yield stamp, payload
