"""Build MuJoCo walls in the same metric frame as the Nav2 map."""

import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np

from rcpt_common.raster import read_pgm
import yaml

from rcpt_bringup.floor_sim import occupancy_pgm, wall_runs
from rcpt_common.floor_map import FloorMap

from .furniture import add_objects
from .mainfloor_scene import add_mainfloor
from .pedestrians import add_pedestrians
from .suite import Obstacle, Pedestrian

SCANNABLE_GROUP = 5
SURVEY_DETAIL_GROUP = 4
SURVEY_DETAIL_GEOM = 'survey_detail_0'


def _grid_geometry(floor: FloorMap):
    resolution = floor.resolution_m
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('the floor resolution must be finite and positive')
    if not floor.grid or len({len(row) for row in floor.grid}) != 1:
        raise ValueError('the simulator needs a rectangular floor grid')
    rows = len(floor.grid)
    for place, (x, y, _) in floor.poses.items():
        cell = (math.floor(x / resolution), rows - 1 - math.floor(y / resolution))
        if cell != floor.places[place]:
            raise ValueError(f'{place!r} pose {x, y} does not match its grid cell; use a bottom-left map origin')
    return rows, resolution, (0.0, 0.0, 0.0), (
        (row, row + 1, col, col + length) for row, col, length in wall_runs(floor)
    )


def _rectangles(occupied: np.ndarray):
    """Merge identical horizontal runs across rows, without changing which pixels are covered."""
    active = {}
    for row, cells in enumerate(occupied):
        edges = np.flatnonzero(np.diff(np.pad(cells, (1, 1))))
        spans = [(int(left), int(right)) for left, right in edges.reshape(-1, 2)]
        next_active = {span: active.pop(span, row) for span in spans}
        for (left, right), top in active.items():
            yield top, row, left, right
        active = next_active
    for (left, right), top in active.items():
        yield top, occupied.shape[0], left, right


def _survey_geometry(nav_map: Path, fit=None):
    params = yaml.safe_load(nav_map.read_text())
    if params.get('mode', 'trinary') != 'trinary':
        raise ValueError(f'expected a trinary occupancy map at {nav_map}')
    resolution = float(params['resolution'])
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError(f'invalid map resolution in {nav_map}')
    origin = tuple(map(float, params['origin']))
    if len(origin) != 3 or not all(map(math.isfinite, origin)):
        raise ValueError(f'expected a finite x, y, yaw origin in {nav_map}')
    pixels = read_pgm(nav_map.parent / params['image'])
    shade = pixels / 255.0
    probability = shade if params['negate'] else 1.0 - shade
    occupied = probability > float(params['occupied_thresh'])
    if fit is not None:
        fit.remove_replaced_walls(occupied, resolution, origin)
    return pixels.shape[0], resolution, origin, _rectangles(occupied)


def write_scene(floor: FloorMap, template: Path, output: Path, g1_model: Path | None = None,
                nav_map: Path | None = None, *, objects: tuple[Obstacle, ...] = (),
                layout: Path | None = None, pedestrians: tuple[Pedestrian, ...] = (),
                robot_model: Path | None = None) -> tuple[Path, Path]:
    """Use the original metric occupancy map when supplied, otherwise generate one from the floor grid."""
    if floor.start not in floor.poses:
        raise ValueError(f'start place {floor.start!r} needs a metric pose')
    for place, pose in floor.poses.items():
        if not all(map(math.isfinite, pose)):
            raise ValueError(f'non-finite pose for {place!r}')
    if layout is not None and nav_map is None:
        raise ValueError('a surveyed scene layout requires its Nav2 map')

    tree = ET.parse(template)
    worldbody = tree.find('worldbody')
    worldbody.find('body[@name="obstacle"]/geom').set('group', str(SCANNABLE_GROUP))
    if nav_map:
        worldbody.find('light').set('directional', 'true')
    if g1_model is not None and robot_model is not None:
        raise ValueError('only one articulated robot model may be selected')
    model = robot_model if robot_model is not None else g1_model
    if model is not None:
        # Add the terrain to Unitree's model while keeping its mesh paths and joint order.
        tree = ET.parse(model)
        compiler = tree.find('compiler')
        meshdir = model.parent / compiler.get('meshdir', '')
        if robot_model is not None:
            output.mkdir(parents=True, exist_ok=True)
            shutil.copytree(meshdir, output / 'robot_assets', dirs_exist_ok=True)
            compiler.set('meshdir', 'robot_assets')
        else:
            compiler.set('meshdir', str(meshdir))
        plane = worldbody.find('geom[@name="floor"]')
        plane.set('contype', '1')
        plane.set('conaffinity', '1')
        if robot_model is not None:
            plane.set('group', '0')
        robot_world = tree.find('worldbody')
        robot_world.extend(element for element in worldbody if element.get('name') != 'base')
        worldbody = robot_world

    fit = add_mainfloor(tree, layout, SCANNABLE_GROUP) if layout else None
    if fit is None:
        geometry = _survey_geometry(nav_map, fit) if nav_map else _grid_geometry(floor)
        rows, resolution, (ox, oy, yaw), boxes = geometry
        c, s = math.cos(yaw), math.sin(yaw)
        for index, (top, bottom, left, right) in enumerate(boxes):
            # PGM starts at the top left; Nav2's origin is the bottom left of the image.
            local_x = (left + right) * resolution / 2
            local_y = (rows - (top + bottom) / 2) * resolution
            x, y = ox + c * local_x - s * local_y, oy + s * local_x + c * local_y
            half_width = (right - left) * resolution / 2
            half_height = (bottom - top) * resolution / 2
            ET.SubElement(worldbody, 'geom', name=f'wall_{index}', type='box',
                          pos=f'{x:.8g} {y:.8g} 0.75', size=f'{half_width:.8g} {half_height:.8g} 0.75', euler=f'0 0 {yaw}',
                          rgba='0.45 0.48 0.54 1', group=str(SCANNABLE_GROUP))

    add_objects(worldbody, objects, SCANNABLE_GROUP, architectural_finishes=layout is not None)
    add_pedestrians(worldbody, pedestrians)

    output.mkdir(parents=True, exist_ok=True)
    scene_path = output / 'floor.xml'
    tree.write(scene_path, encoding='utf-8', xml_declaration=True)
    if nav_map is not None:
        return scene_path, nav_map

    # Choose an integer number of pixels per floor cell so the two maps align at any cell size.
    scale = max(1, round(resolution / 0.05))
    pixel_m = resolution / scale
    (output / 'floor.pgm').write_bytes(occupancy_pgm(floor, pixel_m))
    map_path = output / 'floor.yaml'
    map_path.write_text(yaml.safe_dump({'image': 'floor.pgm', 'resolution': pixel_m, 'origin': [0.0, 0.0, 0.0],
                                        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
                                        'mode': 'trinary'}), encoding='utf-8')
    return scene_path, map_path
