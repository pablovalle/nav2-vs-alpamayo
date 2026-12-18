"""Author kinematic pedestrians, native colliders, and moving avatar visuals."""
from dataclasses import replace
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from rcpt_isaacsim.avatars import AVATARS, DEFAULT_AVATAR
from rcpt_isaacsim.furniture import add_objects, OBJECT_BODY_PREFIX
from rcpt_isaacsim.suite import parse_objects
from rcpt_isaacsim.textured_avatar import Avatar, interpolate
from usd_scene import WORLD, material, mesh, quat, transform, vec3


HALL_ASSETS = {
    'hall_recycling_bin': 'recycling_bin_red',
    'hall_chair': 'chair',
    'hall_armchair': 'armchair',
    'hall_round_table': 'round_table',
    'hall_queue_post': 'queue_post',
}
# Each entry identifies the source origin, the prim-name prefix, and the
# authored axis aligned with the furniture's local +X. The baked sofa and
# lounge tabletop meshes use +Z for that axis.
UNIVERSITY_ASSETS = {
    'lounge_sofa': ('mf_sofa_0_aisle_body', 'mf_sofa_0_aisle_', 2),
    'lounge_table': ('mf_lounge_table_0_top', 'mf_lounge_table_0_', 2),
    'cafe_table': ('mf_cafe_0_base', 'mf_cafe_0_', 0),
    'cafe_stool': ('mf_cafe_0_stool_0_base', 'mf_cafe_0_stool_0_', 0),
}


def _reference_university(stage, root, asset):
    try:
        anchor, prefix, forward_axis = UNIVERSITY_ASSETS[asset]
    except KeyError:
        raise ValueError(f'unknown University furniture asset {asset!r}') from None
    hall = stage.GetPrimAtPath(WORLD + '/Hall')
    if not hall or not hall.GetChild(anchor):
        raise ValueError(f'{asset!r} is missing from the University stage')
    source = UsdGeom.Xformable(hall.GetChild(anchor)).GetLocalTransformation()
    origin = source.ExtractTranslation()
    if asset == 'lounge_sofa':
        # The baked mesh is centered at its inertia frame. The opposing feet
        # locate the placement origin used by the original furniture model.
        feet = (hall.GetChild(prefix + name) for name in ('leg_0_0', 'leg_1_1'))
        a, b = (UsdGeom.Xformable(foot).GetLocalTransformation().ExtractTranslation() for foot in feet)
        origin = (a + b) / 2.0
    x, y, _ = origin
    dx, dy, _ = source.GetRow3(forward_axis)
    yaw = math.degrees(math.atan2(dy, dx))
    frame = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw))
    frame.SetTranslateOnly(Gf.Vec3d(x, y, 0.0))
    local = UsdGeom.Xform.Define(stage, root.GetPath().AppendChild('SourceFrame'))
    local.AddTransformOp().Set(frame.GetInverse())
    shapes = []
    for part in hall.GetChildren():
        name = part.GetName()
        if not name.startswith(prefix) or (asset == 'cafe_table' and name.startswith(prefix + 'stool_')):
            continue
        shape = stage.DefinePrim(local.GetPath().AppendChild(name))
        shape.GetReferences().AddInternalReference(part.GetPath())
        finish, _ = UsdShade.MaterialBindingAPI(part).ComputeBoundMaterial()
        if finish:
            UsdShade.MaterialBindingAPI.Apply(shape).Bind(finish)
        if shape.IsA(UsdGeom.Mesh):
            UsdPhysics.MeshCollisionAPI.Apply(shape).CreateApproximationAttr('convexHull')
        shapes.append(UsdGeom.Gprim(shape))
    return shapes


def _reference_hall(stage, root, asset):
    try:
        name = HALL_ASSETS[asset]
    except KeyError:
        raise ValueError(f'unknown Mu Hall furniture asset {asset!r}') from None
    asset_path = Path(__file__).resolve().parent / 'hall_mu' / 'assets' / 'objects' / f'{name}.usdc'
    if not asset_path.is_file():
        raise FileNotFoundError(asset_path)
    reference = UsdGeom.Xform.Define(stage, root.GetPath().AppendChild('NativeAsset')).GetPrim()
    reference.GetReferences().AddReference(str(asset_path), '/Asset')
    return [UsdGeom.Gprim(part) for part in Usd.PrimRange(reference)
            if part.HasAPI(UsdPhysics.CollisionAPI)]


def add_native_obstacle(stage, obj, name, *, hall):
    """Place a copy of the visual model with its native collision geometry."""
    root = UsdGeom.Xform.Define(stage, WORLD + '/Objects/' + Tf.MakeValidIdentifier(name))
    yaw = math.radians(obj.yaw_deg) / 2.0
    transform(root, (obj.x_m, obj.y_m, 0.0), (math.cos(yaw), 0.0, 0.0, math.sin(yaw)))
    shapes = _reference_hall(stage, root, obj.asset) if hall else _reference_university(stage, root, obj.asset)
    if not shapes:
        raise ValueError(f'native asset {obj.asset!r} has no collision shapes')
    return shapes


class Actors:
    def __init__(self, stage, people, objects, avatar_root, texture_dir, *, hall=False):
        self.roots = {}
        self.scannable = {}
        self.skins = {}
        models = {}
        for person, description in people.items():
            body = self.root(stage, person, (*description['pose'][:2], 0.), kinematic=True)
            collider = UsdGeom.Capsule.Define(stage, body + '/Capsule')
            collider.CreateAxisAttr('Z')
            collider.CreateRadiusAttr(.23)
            collider.CreateHeightAttr(1.19)
            collider.AddTranslateOp().Set(Gf.Vec3d(0, 0, .845))
            collider.MakeInvisible()
            self.collider(collider, 'pedestrian', person)
            avatar_id = description['avatar'] or DEFAULT_AVATAR
            if avatar_id not in models:
                entry = AVATARS[avatar_id]
                avatar = Avatar(entry.read(avatar_root), walk_clip=entry.walk_clip, idle_clip=entry.idle_clip)
                names = avatar.extract_textures(Tf.MakeValidIdentifier(avatar_id), texture_dir)
                finishes = [material(stage, name, (1, 1, 1, 1), texture='./textures/' + name + '.png',
                                     roughness=.8) for name in names]
                models[avatar_id] = avatar, finishes
            avatar, finishes = models[avatar_id]
            meshes = []
            for index, (part, finish) in enumerate(zip(avatar.parts, finishes)):
                uv = part['uv'].copy()
                uv[:, 1] = 1 - uv[:, 1]
                shape = mesh(stage, body + f'/Outfit_{index}', avatar.idle[1][index][0], part['faces'], uv)
                UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(finish)
                meshes.append(shape)
            self.skins[person] = (avatar, meshes, None, 0., 0.)

        obstacle = self.root(stage, 'service_obstacle', (0., 0., -5.), kinematic=True)
        shape = UsdGeom.Cylinder.Define(stage, obstacle + '/Cylinder')
        shape.CreateAxisAttr('Z')
        shape.CreateRadiusAttr(.3)
        shape.CreateHeightAttr(1.1)
        shape.AddTranslateOp().Set(Gf.Vec3d(0, 0, .55))
        orange = material(stage, 'ServiceObstacle', (.76, .24, .075, 1.))
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(orange)
        self.collider(shape, 'object', 'obstacle')

        generic = []
        for index, obj in enumerate(parse_objects(objects)):
            name = obj.id or f'object-{index + 1:02d}'
            if getattr(obj, 'asset', None):
                for shape in add_native_obstacle(stage, obj, name, hall=hall):
                    self.collider(shape, 'object', name)
            else:
                generic.append(replace(obj, id=name))
        generated = ET.Element('objects')
        add_objects(generated, generic, 5)
        for body in generated:
            name = body.get('name').removeprefix(OBJECT_BODY_PREFIX)
            root = UsdGeom.Xform.Define(stage, WORLD + '/Objects/' + Tf.MakeValidIdentifier(name))
            transform(root, map(float, body.get('pos').split()), tuple(map(float, body.get('quat').split())))
            for index, geom in enumerate(body):
                size = tuple(map(float, geom.get('size').split()))
                path = str(root.GetPath()) + f'/Shape_{index}'
                if geom.get('type') == 'box':
                    shape = UsdGeom.Cube.Define(stage, path)
                    shape.CreateSizeAttr(2.)
                else:
                    shape = UsdGeom.Cylinder.Define(stage, path)
                    shape.CreateAxisAttr('Z')
                    shape.CreateRadiusAttr(size[0])
                    shape.CreateHeightAttr(2 * size[1])
                shape.AddTranslateOp().Set(Gf.Vec3d(*map(float, geom.get('pos').split())))
                if geom.get('type') == 'box':
                    shape.AddScaleOp().Set(vec3(size))
                color = tuple(map(float, geom.get('rgba').split()))
                finish = material(stage, 'Object_' + Tf.MakeValidIdentifier(name) + f'_{index}', color)
                UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(finish)
                if geom.get('contype') != '0':
                    self.collider(shape, 'object', name)
        self.move({person: (*data['pose'][:2], 0., data['pose'][2]) for person, data in people.items()})

    def root(self, stage, name, position, *, kinematic):
        path = WORLD + '/Actors/' + Tf.MakeValidIdentifier(name)
        root = UsdGeom.Xform.Define(stage, path)
        rigid = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        rigid.CreateKinematicEnabledAttr(kinematic)
        translate, rotate = root.AddTranslateOp(), root.AddOrientOp()
        translate.Set(Gf.Vec3d(*position))
        rotate.Set(quat((1., 0., 0., 0.)))
        self.roots[name] = translate, rotate
        return path

    def collider(self, shape, kind, name):
        UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        self.scannable[str(shape.GetPath())] = (kind, name)

    def move(self, poses):
        for name, (x, y, z, yaw) in poses.items():
            translate, rotate = self.roots[name]
            position = Gf.Vec3d(x, y, z)
            orientation = quat((math.cos(yaw/2), 0., 0., math.sin(yaw/2)))
            if translate.Get() != position:
                translate.Set(position)
            if rotate.Get() != orientation:
                rotate.Set(orientation)

    def animate(self, poses, seconds, dt):
        for name, (avatar, meshes, previous, distance, blend) in self.skins.items():
            xy = np.array(poses[name][:2])
            delta = 0. if previous is None else np.linalg.norm(xy - previous)
            distance += delta
            blend += min(1., dt/.20) * (min(1., delta/(dt*.42)) - blend)
            self.skins[name] = (avatar, meshes, xy, distance, blend)
            idle_duration, idle_parts = avatar.idle
            walk_parts = avatar.walk[1]
            for shape, idle, walk in zip(meshes, idle_parts, walk_parts):
                points = ((1-blend)*interpolate(idle, seconds % idle_duration / idle_duration)
                          + blend*interpolate(walk, distance/.94 % 1))
                shape.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
