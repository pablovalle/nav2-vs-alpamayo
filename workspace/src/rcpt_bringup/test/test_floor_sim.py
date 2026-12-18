from pathlib import Path

from rcpt_bringup.floor_sim import occupancy_pgm, wall_runs, write_sim_files
from rcpt_common.floor_map import load_floor_map

MAP = Path(__file__).parents[1] / 'maps' / 'example_floor.yaml'


def test_wall_runs_cover_every_wall_cell():
    fm = load_floor_map(MAP)
    covered = {(cy, cx + i) for cy, cx, n in wall_runs(fm) for i in range(n)}
    walls = {(cy, cx) for cy, row in enumerate(fm.grid) for cx, c in enumerate(row) if c == '#'}
    assert covered == walls


def test_place_poses_are_free_in_the_occupancy_map():
    fm = load_floor_map(MAP)
    pgm = occupancy_pgm(fm, 0.05)
    header, pixels = pgm.split(b'255\n', 1)
    width, height = map(int, header.split()[1:3])
    for x, y, _ in fm.poses.values():
        col, row = int(x / 0.05), height - 1 - int(y / 0.05)   # pgm row 0 is the top (largest y)
        assert pixels[row * width + col] == 254


def test_write_sim_files(tmp_path):
    paths = write_sim_files(load_floor_map(MAP), tmp_path)
    assert all(p.exists() for p in paths.values())
    assert 'floor_map.pgm' in paths['map'].read_text()
