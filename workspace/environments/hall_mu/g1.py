"""Compose the Hall MJCF with the same G1 used at the university."""
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from rcpt_mujoco.g1 import G1World, MODEL

HERE = Path(__file__).resolve().parent


def compose_g1(asset_root, output, hall_source=HERE / 'scene/hall.xml'):
    source = asset_root / MODEL
    robot = ET.parse(source).getroot()
    hall = ET.parse(hall_source).getroot()
    compiler = hall.find('compiler')
    for key in ('meshdir', 'texturedir'):
        compiler.set(key, str((hall_source.parent / compiler.get(key)).resolve()))
    for include in hall.findall('include'):
        include.set('file', str((hall_source.parent / include.get('file')).resolve()))
    meshdir = source.parent / robot.find('compiler').get('meshdir')
    for mesh in robot.iter('mesh'):
        mesh.set('file', str(meshdir / mesh.get('file')))
    pelvis = robot.find('worldbody/body')
    for geom in pelvis.iter('geom'):
        geom.set('group', '2')
    from rcpt_mujoco.rgb_camera import add_g1_head_camera_mount_xml
    add_g1_head_camera_mount_xml(pelvis, group='2')
    ET.SubElement(pelvis, 'camera', name='g1_front', pos='.19 0 .50',
                  xyaxes='0 -1 0 0 0 1', fovy='60')
    for section in ('default', 'asset', 'worldbody', 'actuator', 'sensor'):
        element = robot.find(section)
        if element is not None:
            hall.append(element)
    ET.ElementTree(hall).write(output)
    return output


def load_g1(asset_root, spawn):
    with TemporaryDirectory(prefix='hall-g1-') as directory:
        scene = compose_g1(asset_root, Path(directory) / 'hall_g1.xml')
        return G1World(scene, spawn, None, asset_root)
