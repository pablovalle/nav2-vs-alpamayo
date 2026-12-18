import math
from pathlib import Path
import random

import numpy as np
import pytest

from rcpt_common.floor_map import load_floor_map
from rcpt_mujoco.lidar_band import BandLidar, BandParams, DelayLine
from rcpt_mujoco.scene import write_scene
from rcpt_mujoco.world import PlanarWorld

SHARE = Path(__file__).resolve().parents[1]
CLEAN = BandParams(noise_std_m=0.0, noise_per_m=0.0, dropout=0.0)


def wall_raycast(distance, top=10.0, bottom=0.0):
    """A wall across +x at `distance` from the origin, from `bottom` to `top` metres above the floor; the floor at z = 0."""

    def raycast(origin, directions, hit_ids, distances, max_range):
        dx, dz = directions[:, 0], directions[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            t_wall = np.where(dx > 1e-9, (distance - origin[0]) / dx, np.inf)
            z_wall = origin[2] + t_wall * dz
            t_wall = np.where((z_wall >= bottom) & (z_wall <= top), t_wall, np.inf)
            t_floor = np.where(dz < -1e-9, -origin[2] / dz, np.inf)
        t = np.minimum(t_wall, t_floor)
        distances[:] = np.where(t <= max_range, t, -1.0)
        hit_ids[:] = np.where(t <= max_range, 0, -1)

    return raycast


def ahead(lidar, scans=50, **wall):
    """The beam straight ahead over several scans."""
    i = int(np.argmin(np.abs(lidar.azimuths)))
    return np.array([lidar.scan(0.0, 0.0, 0.0)[i] for _ in range(scans)])


def test_beam_layout_matches_the_robot():
    lidar = BandLidar(wall_raycast(5.0))
    assert lidar.beams == 723 == len(lidar.scan(0, 0, 0))


@pytest.mark.parametrize('distance', [0.6, 1.0, 3.0, 5.0, 10.0])
def test_walls_in_the_band_are_seen_at_their_distance(distance):
    ranges = ahead(BandLidar(wall_raycast(distance), CLEAN, random.Random(1)))
    seen = ranges[np.isfinite(ranges)]
    assert len(seen) == len(ranges)
    assert seen == pytest.approx(distance, abs=0.01)


def test_far_walls_are_seen_most_of_the_time():
    ranges = ahead(BandLidar(wall_raycast(19.0), CLEAN, random.Random(1)), scans=200)
    assert 0.4 < np.isfinite(ranges).mean() < 0.9


def test_low_things_and_things_close_below_the_lowest_ray_are_invisible():
    # Below the band anywhere.
    assert not np.isfinite(ahead(BandLidar(wall_raycast(2.0, top=0.2), CLEAN))).any()
    # 0.5 m away the lowest ray (-52 deg) passes at ~0.66 m: a 0.5 m high box there is never seen; a 0.8 m one is
    # (its face between 0.66 and 0.8 m spans the lowest ~7 deg of the field of view).
    assert not np.isfinite(ahead(BandLidar(wall_raycast(0.5, top=0.5), CLEAN))).any()
    assert np.isfinite(ahead(BandLidar(wall_raycast(0.5, top=0.8), CLEAN))).all()
    # A thin rim seen only by a narrow elevation window flickers: the top 5 cm of a 0.7 m box 0.8 m away.
    rim = ahead(BandLidar(wall_raycast(0.8, top=0.7, bottom=0.65), CLEAN, random.Random(3)), scans=200)
    assert 0.1 < np.isfinite(rim).mean() < 0.9


def test_overhangs_in_the_band_are_seen():
    # A table top or a counter: 0.7-0.75 m high, nothing below. Flickers but is there in most scans.
    ranges = ahead(BandLidar(wall_raycast(2.0, top=0.75, bottom=0.7), CLEAN, random.Random(4)), scans=200)
    assert 0.2 < np.isfinite(ranges).mean() < 1.0
    assert ranges[np.isfinite(ranges)] == pytest.approx(2.0, abs=0.01)


def test_noise_and_dropout_match_the_robot():
    ranges = ahead(BandLidar(wall_raycast(3.0), BandParams(), random.Random(2)), scans=2000)
    seen = ranges[np.isfinite(ranges)]
    assert 0.01 < 1 - len(seen) / len(ranges) < 0.035
    assert np.std(seen - 3.0) == pytest.approx(0.006 + 0.0025 * 3, rel=0.15)


def test_delay_line_keeps_order_and_the_measured_latency():
    line = DelayLine(rng=random.Random(5))
    delays, last = [], -1.0
    for i in range(2000):
        t = i * 0.1
        line.push(t, i)
        for stamp, payload in line.due(t):
            assert stamp > last
            last = stamp
            delays.append(t - stamp)
    # Due times are checked on the 0.1 s scan grid here, so the delays are rounded up to it.
    assert np.median(delays) == pytest.approx(0.1)
    line = DelayLine(rng=random.Random(5))
    raw = [line.p.latency_s + line.rng.expovariate(1 / line.p.latency_jitter_s) for _ in range(5000)]
    assert np.median(raw) == pytest.approx(0.067, abs=0.005)
    assert np.percentile(raw, 90) == pytest.approx(0.108, abs=0.01)


def test_band_scan_on_the_validation_floor(tmp_path):
    floor = load_floor_map(SHARE / 'config' / 'validation_floor.yaml')
    scene, _ = write_scene(floor, SHARE / 'scenes' / 'planar_g1.xml', tmp_path)
    world = PlanarWorld(scene, floor.poses[floor.start], (4.8, 2.5))
    lidar = BandLidar(world.raycast, CLEAN, random.Random(0))
    plane = world.scan()
    band = lidar.scan(*world.pose)
    ahead_plane = plane[len(plane) // 2]
    ahead_band = band[int(np.argmin(np.abs(lidar.azimuths)))]
    assert ahead_band == pytest.approx(ahead_plane, abs=0.05)
    assert np.isfinite(band).mean() > 0.9
    assert math.isinf(band.max()) or band[np.isfinite(band)].max() <= 20.0
