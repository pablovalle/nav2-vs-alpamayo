"""Bake the Hall MU survey and modular OpenUSD object assets into a portable Isaac Sim stage."""
import json
import math
from pathlib import Path
import shutil

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, UsdUtils
import yaml

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / 'environments/hall_mu'
TARGET = HERE / 'hall.usdc'
ASSETS_OBJECTS = HERE / 'assets/objects'


def camera(stage, name, eye, target, fovy):
    view = UsdGeom.Camera.Define(stage, name)
    matrix = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
    view.AddTransformOp().Set(matrix.GetInverse())
    view.CreateHorizontalApertureAttr(36.)
    view.CreateVerticalApertureAttr(20.25)
    view.CreateFocalLengthAttr(20.25 / (2 * math.tan(math.radians(fovy) / 2)))
    view.CreateClippingRangeAttr(Gf.Vec2f(.025, 200))
    return view


def lighting(stage, layout):
    roof = layout['roof']
    envelope = layout['envelope']
    for prim in list(stage.GetPrimAtPath('/World').GetChildren()):
        if prim.GetName().startswith('Light_Xform_'):
            stage.RemovePrim(prim.GetPath())
    sky = UsdLux.DomeLight.Define(stage, '/World/Lights/Daylight')
    sky.CreateColorAttr(Gf.Vec3f(.84, .91, 1.))
    sky.CreateIntensityAttr(1000.)
    sun = UsdLux.DistantLight.Define(stage, '/World/Lights/AfternoonSun')
    sun.CreateAngleAttr(6.)
    sun.CreateIntensityAttr(1600.)
    sun.CreateEnableColorTemperatureAttr(True)
    sun.CreateColorTemperatureAttr(5600.)
    sun.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(18, -18, 12), Gf.Vec3d(10, 7, 0), Gf.Vec3d(0, 0, 1)).GetInverse())
    for y_index, y in enumerate(roof['linear_tracks_y']):
        for x_index, x in enumerate((-1., 5., 11.)):
            light = UsdLux.RectLight.Define(stage, f'/World/Lights/Track_{y_index}_{x_index}')
            light.AddTranslateOp().Set(Gf.Vec3d(x, y, roof['light_z']-.065))
            light.CreateWidthAttr(3.8)
            light.CreateHeightAttr(.11)
            light.CreateIntensityAttr(8500.)
            light.CreateEnableColorTemperatureAttr(True)
            light.CreateColorTemperatureAttr(4200.)
            light.GetPrim().CreateAttribute('visibleInPrimaryRay', Sdf.ValueTypeNames.Bool).Set(False)
    for index, (x, y, z) in enumerate(((0., 7., 2.91), (18., 2., 3.8), (18., 7., 3.8), (18., 12., 3.8))):
        light = UsdLux.RectLight.Define(stage, f'/World/Lights/Fill_{index}')
        light.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        light.CreateWidthAttr(4.)
        light.CreateHeightAttr(2.)
        light.CreateIntensityAttr(6200.)
        light.GetPrim().CreateAttribute('visibleInPrimaryRay', Sdf.ValueTypeNames.Bool).Set(False)

    for side, wall_y, tilt in (('Front', envelope['ymin'] + .82, 62.),
                              ('Rear', envelope['ymax'] - .22, -62.)):
        for index, x in enumerate((-2., 3., 8., 13., 18.)):
            light = UsdLux.RectLight.Define(stage, f'/World/Lights/Window{side}_{index}')
            light.AddTranslateOp().Set(Gf.Vec3d(x, wall_y, 3.08))
            light.AddRotateXOp().Set(tilt)
            light.CreateWidthAttr(4.4)
            light.CreateHeightAttr(2.4)
            light.CreateIntensityAttr(5500.)
            light.CreateSpecularAttr(0.)
            light.CreateEnableColorTemperatureAttr(True)
            light.CreateColorTemperatureAttr(6400.)
            light.GetPrim().CreateAttribute('visibleInPrimaryRay', Sdf.ValueTypeNames.Bool).Set(False)


def tune_shaders(stage):
    for prim in stage.Traverse():
        shader = UsdShade.Shader(prim)
        if not shader or shader.GetIdAttr().Get() != 'UsdPreviewSurface':
            continue
        name = str(prim.GetPath()).lower()
        opacity = shader.GetInput('opacity')
        if opacity and opacity.Get() is not None and opacity.Get() < 1.:
            # Thin architectural/cabinet glazing: low IOR avoids solid-block total internal reflection in RTX.
            shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.)
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.10)
            shader.CreateInput('ior', Sdf.ValueTypeNames.Float).Set(1.03)
            opacity.Set(max(float(opacity.Get()), .12))
        elif 'tile_floor' in name:
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.34)
        elif 'shutter' in name or 'brushed_metal' in name:
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.4)
            shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(.35)


def export_portable_object_assets(source_stage):
    src_obj_dir = SOURCE / 'export/objects'
    if ASSETS_OBJECTS.is_dir():
        shutil.rmtree(ASSETS_OBJECTS)
    ASSETS_OBJECTS.mkdir(parents=True, exist_ok=True)
    for src_usdc in sorted(src_obj_dir.glob('*.usdc')):
        dst_usdc = ASSETS_OBJECTS / src_usdc.name
        astage = Usd.Stage.Open(str(src_usdc))
        # Copy referenced materials into /Asset/Materials so each object .usdc is 100% standalone
        UsdGeom.Scope.Define(astage, '/Asset/Materials')
        copied_mats = {}
        for vprim in astage.GetPrimAtPath('/Asset/Visuals').GetChildren():
            mpath = vprim.GetCustomDataByKey('mujoco:material_path')
            if not mpath:
                continue
            mat_name = Path(mpath).name
            local_mat_path = f'/Asset/Materials/{mat_name}'
            if mpath not in copied_mats:
                Sdf.CopySpec(source_stage.GetRootLayer(), Sdf.Path(mpath),
                             astage.GetRootLayer(), Sdf.Path(local_mat_path))
                # Update internal shader connections & texture paths relative to assets/objects/
                for p in Usd.PrimRange(astage.GetPrimAtPath(local_mat_path)):
                    for prop in p.GetProperties():
                        if isinstance(prop, Usd.Relationship):
                            targets = [Sdf.Path(str(t).replace(mpath, local_mat_path)) for t in prop.GetTargets()]
                            if targets:
                                prop.SetTargets(targets)
                        elif isinstance(prop, Usd.Attribute):
                            conns = [Sdf.Path(str(c).replace(mpath, local_mat_path)) for c in prop.GetConnections()]
                            if conns:
                                prop.SetConnections(conns)
                    tex_attr = p.GetAttribute('inputs:file')
                    if tex_attr and tex_attr.GetTypeName() == Sdf.ValueTypeNames.Asset and tex_attr.Get():
                        tname = Path(tex_attr.Get().path).name
                        tex_attr.Set(Sdf.AssetPath('../../textures/' + tname))
                copied_mats[mpath] = UsdShade.Material(astage.GetPrimAtPath(local_mat_path))
            mesh_prim = astage.GetPrimAtPath(str(vprim.GetPath()) + '/mesh')
            if mesh_prim:
                UsdShade.MaterialBindingAPI.Apply(mesh_prim).Bind(copied_mats[mpath])
        tune_shaders(astage)
        astage.GetRootLayer().Export(str(dst_usdc))
        _, _, missing_obj = UsdUtils.ComputeAllDependencies(str(dst_usdc))
        if missing_obj:
            raise RuntimeError(f'Missing dependencies in {dst_usdc}: {missing_obj}')


def main():
    source = Usd.Stage.Open(str(SOURCE / 'export/hall.usdc'))
    if source is None:
        raise RuntimeError('Build environments/hall_mu/export/hall.usdc first')
    layout = yaml.safe_load((SOURCE / 'config/layout.yaml').read_text())
    (HERE / 'textures').mkdir(parents=True, exist_ok=True)
    for prim in source.Traverse():
        texture = prim.GetAttribute('inputs:file')
        if not texture or texture.GetTypeName() != Sdf.ValueTypeNames.Asset or not texture.Get():
            continue
        name = Path(texture.Get().path).name
        selected = 'exit_mobile.png' if name == 'exit.png' else name
        if selected == name:
            shutil.copyfile(SOURCE / 'assets/textures' / name, HERE / 'textures' / name)
        if not (HERE / 'textures' / selected).is_file():
            raise FileNotFoundError(selected)
        texture.Set(Sdf.AssetPath('./textures/' + selected))

    tune_shaders(source)
    export_portable_object_assets(source)

    physics = source.GetPrimAtPath('/World/Physics')
    physics.AddAppliedSchema('PhysxSceneAPI')
    for key, kind, value in (
        ('timeStepsPerSecond', Sdf.ValueTypeNames.UInt, 500),
        ('solverType', Sdf.ValueTypeNames.Token, 'TGS'),
        ('broadphaseType', Sdf.ValueTypeNames.Token, 'MBP'),
        ('enableGPUDynamics', Sdf.ValueTypeNames.Bool, False),
        ('enableCCD', Sdf.ValueTypeNames.Bool, True),
        ('enableStabilization', Sdf.ValueTypeNames.Bool, True),
    ):
        physics.CreateAttribute('physxScene:' + key, kind, custom=False).Set(value)
    lighting(source, layout)
    for view in json.loads((SOURCE / 'config/views.json').read_text()):
        camera(source, '/World/Cameras/' + view['name'], view['eye'], view['target'], view['fovy'])
    spawn = layout['robot']['spawn']
    hall = source.GetDefaultPrim()
    hall.SetCustomDataByKey('hall:go2Spawn', Gf.Vec3d(*spawn))
    hall.SetCustomDataByKey('hall:cameraMount', Gf.Vec3d(*layout['robot']['camera_position_in_body']))
    hall.SetCustomDataByKey('hall:cameraFovy', float(layout['robot']['camera_fovy_deg']))
    candidate = HERE / 'hall.new.usdc'
    if not source.GetRootLayer().Export(str(candidate)):
        raise RuntimeError(f'Could not export {candidate}')
    dest = Sdf.Layer.FindOrOpen(str(candidate))
    objs_scope = dest.GetPrimAtPath('/World/Objects')
    if objs_scope:
        for obj_prim in objs_scope.nameChildren:
            asset_info = dict(obj_prim.assetInfo)
            atype = asset_info.get('name')
            if atype:
                rel_asset = f'./assets/objects/{atype}.usdc'
                obj_prim.referenceList.explicitItems = [Sdf.Reference(rel_asset)]
                asset_info['identifier'] = Sdf.AssetPath(rel_asset)
                obj_prim.assetInfo = asset_info
    dest.Save()
    _, _, missing = UsdUtils.ComputeAllDependencies(str(candidate))
    if missing:
        raise RuntimeError(f'Missing Hall dependencies: {missing}')
    candidate.replace(TARGET)
    navigation = SOURCE / 'navigation'
    if (navigation / 'map.yaml').is_file():
        bundle = HERE / 'navigation'
        bundle.mkdir(exist_ok=True)
        for name in ('map.yaml', 'map.pgm', 'places.yaml', 'site.yaml'):
            shutil.copyfile(navigation / name, bundle / name)
        config = HERE / 'config'
        config.mkdir(exist_ok=True)
        shutil.copyfile(SOURCE / 'config/destinations.yaml', config / 'destinations.yaml')
    print(f'{TARGET} ({len(list(ASSETS_OBJECTS.glob("*.usdc")))} modular object assets)')


if __name__ == '__main__':
    main()
