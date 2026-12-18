"""Builds a Gazebo world and a Nav2 occupancy map from a floor-map grid, so the escort adapter can be tested in
simulation against the same places it uses on the robot. Map frame origin = the grid's bottom-left corner,
x right, y up (grid rows grow down), so a cell (cx, cy) is centred at ((cx + .5) * res, (rows - cy - .5) * res)."""
from __future__ import annotations

from pathlib import Path

from rcpt_common.floor_map import FloorMap

WALL_HEIGHT_M = 1.0
MAP_RESOLUTION_M = 0.05


def wall_runs(fm: FloorMap) -> list[tuple[int, int, int]]:
    """Horizontal runs of wall cells as (row, first column, length), one Gazebo box each."""
    runs = []
    for cy, row in enumerate(fm.grid):
        cx = 0
        while cx < len(row):
            if row[cx] == '#':
                start = cx
                while cx < len(row) and row[cx] == '#':
                    cx += 1
                runs.append((cy, start, cx - start))
            else:
                cx += 1
    return runs


def world_sdf(fm: FloorMap) -> str:
    res, rows = fm.resolution_m, len(fm.grid)
    links = []
    for i, (cy, cx, n) in enumerate(wall_runs(fm)):
        x, y = (cx + n / 2) * res, (rows - cy - 0.5) * res
        size = f'{n * res} {res} {WALL_HEIGHT_M}'
        geom = f'<geometry><box><size>{size}</size></box></geometry>'
        links.append(f'''    <link name="wall_{i}"><pose>{x} {y} {WALL_HEIGHT_M / 2} 0 0 0</pose>
      <collision name="c">{geom}</collision><visual name="v">{geom}</visual></link>''')
    walls = '\n'.join(links)
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="floor">
    <physics type="ode"><real_time_update_rate>1000</real_time_update_rate><max_step_size>0.001</max_step_size></physics>
    <light name="sun" type="directional"><direction>-0.5 0.1 -0.9</direction></light>
    <model name="ground"><static>true</static><link name="l">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></visual>
    </link></model>
    <model name="walls"><static>true</static>
{walls}
    </model>
  </world>
</sdf>
'''


def occupancy_pgm(fm: FloorMap, resolution_m: float = MAP_RESOLUTION_M) -> bytes:
    """Binary PGM, first row = top of the map (largest y), as map_server expects. 0 = wall, 254 = free."""
    scale = round(fm.resolution_m / resolution_m)
    width = max(len(r) for r in fm.grid) * scale
    pixels = bytearray()
    for row in fm.grid:
        line = bytearray()
        for cx in range(width // scale):
            line += bytes([0 if cx >= len(row) or row[cx] == '#' else 254]) * scale
        pixels += bytes(line) * scale
    return f'P5\n{width} {len(fm.grid) * scale}\n255\n'.encode() + bytes(pixels)


def write_sim_files(fm: FloorMap, out_dir: str | Path) -> dict[str, Path]:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = {'world': out / 'floor.world', 'map': out / 'floor_map.yaml', 'pgm': out / 'floor_map.pgm'}
    paths['world'].write_text(world_sdf(fm))
    paths['pgm'].write_bytes(occupancy_pgm(fm))
    paths['map'].write_text(f'image: {paths["pgm"].name}\nresolution: {MAP_RESOLUTION_M}\norigin: [0.0, 0.0, 0.0]\n'
                            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n')
    return paths
