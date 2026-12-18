"""Distance queries using the USD collision shapes and the live PhysX link poses."""

from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from pxr import UsdGeom, UsdPhysics

from usd_scene import ROBOT


def _xml_numbers(values):
    return ' '.join(f'{value:.12g}' for value in values)


def _decompose(transform):
    """USD matrices act on row vectors; MuJoCo uses column-vector rotations."""
    linear = np.asarray(transform, dtype=float)[:3, :3]
    scale = np.linalg.norm(linear, axis=1)
    if np.any(scale <= 0):
        raise ValueError('collision transform has a zero scale')
    rotation = linear / scale[:, None]
    if np.linalg.det(rotation) < 0 or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5):
        raise ValueError('reflected or sheared collision shapes are unsupported')
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, np.ascontiguousarray(rotation.T).ravel())
    return np.asarray(transform.ExtractTranslation()), quat, scale


def _geom(prim, name, scale, assets):
    kind = prim.GetTypeName()
    if kind == 'Mesh':
        approximation = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get()
        if approximation != 'convexHull':
            raise ValueError(f'{prim.GetPath()} is not a single convex collider')
        points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get()) * scale
        ET.SubElement(assets, 'mesh', name=name, vertex=_xml_numbers(points.ravel()))
        return {'type': 'mesh', 'mesh': name}
    if kind == 'Cube':
        half_sides = scale * UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
        return {'type': 'box', 'size': _xml_numbers(half_sides)}
    if kind == 'Sphere' and np.allclose(scale, scale[0]):
        return {'type': 'sphere', 'size': str(UsdGeom.Sphere(prim).GetRadiusAttr().Get() * scale[0])}
    if kind in ('Cylinder', 'Capsule'):
        shape = getattr(UsdGeom, kind)(prim)
        if shape.GetAxisAttr().Get() == 'Z' and np.isclose(scale[0], scale[1]):
            sizes = (shape.GetRadiusAttr().Get() * scale[0], shape.GetHeightAttr().Get() * scale[2] / 2)
            return {'type': kind.lower(), 'size': _xml_numbers(sizes)}
    raise ValueError(f'unsupported collision shape: {prim.GetPath()} ({kind})')


class ColliderDistances:
    """MuJoCo is used as a geometry query library. PhysX still moves the robot."""

    def __init__(self, stage, robot, environment, targets, *, robot_path=ROBOT):
        self.robot = robot
        self.stage = stage
        self.links = {str(path): index for index, path in enumerate(robot.link_paths[0])}
        coordinates = UsdGeom.XformCache()
        xml = ET.Element('mujoco')
        assets = ET.SubElement(xml, 'asset')
        bodies = ET.SubElement(xml, 'worldbody')
        shapes = []
        for prim in stage.Traverse():
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:
                continue
            path = str(prim.GetPath())
            is_robot = path.startswith(robot_path + '/')
            entity = environment.get(path, ('environment', prim.GetName()))[1]
            if not is_robot and entity not in targets:
                continue
            parent = prim
            link = None
            if is_robot:
                while parent and str(parent.GetPath()) not in self.links:
                    parent = parent.GetParent()
                if not parent:
                    raise ValueError(f'no PhysX link owns {path}')
                link = self.links[str(parent.GetPath())]
            transform = coordinates.GetLocalToWorldTransform(prim)
            relative = transform * coordinates.GetLocalToWorldTransform(parent).GetInverse() if is_robot else transform
            position, orientation, scale = _decompose(relative)
            name = f'collider_{len(shapes)}'
            try:
                parameters = _geom(prim, name, scale, assets)
            except ValueError as exc:
                if is_robot:
                    raise
                print(f'Clearance target {entity} unavailable: {exc}', flush=True)
                parameters = None
            shapes.append((name, link, path, entity, str(parent.GetName()), parameters is not None))
            if parameters is None:
                continue
            body = ET.SubElement(bodies, 'body', name=name, mocap='true')
            if is_robot:
                parameters.update(pos=_xml_numbers(position), quat=_xml_numbers(orientation))
            ET.SubElement(body, 'geom', name=name, **parameters)

        self.model = mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
        self.data = mujoco.MjData(self.model)
        self.moving = []
        self.environment = {}
        self.robot_geoms = []
        incomplete = set()
        for name, link, path, entity, part, supported in shapes:
            if not supported:
                incomplete.add(entity)
                continue
            geom = int(self.model.geom(name).id)
            mocap = int(self.model.body(name).mocapid[0])
            if link is None:
                self.environment.setdefault(entity, []).append(geom)
                self.moving.append((mocap, self.stage.GetPrimAtPath(path)))
            else:
                self.robot_geoms.append((geom, part))
                self.moving.append((mocap, link))
        for name in incomplete:
            self.environment.pop(name, None)

    def measure(self):
        if not self.environment:
            return {}
        links = self.robot.get_link_transforms()[0]
        coordinates = UsdGeom.XformCache()
        for mocap, location in self.moving:
            if isinstance(location, int):
                x, y, z, qx, qy, qz, qw = links[location]
                position, orientation = (x, y, z), (qw, qx, qy, qz)
            else:
                position, orientation, _ = _decompose(coordinates.GetLocalToWorldTransform(location))
            self.data.mocap_pos[mocap] = position
            self.data.mocap_quat[mocap] = orientation
        mujoco.mj_kinematics(self.model, self.data)
        distances = {}
        for entity, targets in self.environment.items():
            closest = (float('inf'), '')
            for target in targets:
                for geom, part in self.robot_geoms:
                    gap = mujoco.mj_geomDistance(self.model, self.data, geom, target, 1000.0, None)
                    closest = min(closest, (gap, part))
            if closest[0] < 1000.0:
                distances[entity] = {'distance_m': max(0.0, closest[0]), 'part': closest[1]}
        return distances
