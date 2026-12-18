#!/usr/bin/env python3
"""Export the static hall, modular OpenUSD object assets (with collisions) and shared textures.

Run with the optional usd-core / omni.usd.libs dependency.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import argparse
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
import mujoco
from mujoco.usd.exporter import USDExporter
import numpy as np
from pxr import Gf,Kind,Sdf,Usd,UsdGeom,UsdPhysics,UsdShade,Vt
from geometry import ROOT


class SharedTextures(USDExporter):
    def _load_textures(self):
        declared={e.get('name'):e.get('file') for e in ET.parse(ROOT/'scene/materials.xml').getroot().iter('texture') if e.get('file')}
        self.texture_files=[]
        for i in range(self.model.ntex):
            name=self.model.texture(i).name
            self.texture_files.append('../assets/textures/'+declared[name] if name in declared else '')


def set_xform(prim,position,rotation):
    x=UsdGeom.Xformable(prim);x.ClearXformOpOrder()
    q=np.empty(4);mujoco.mju_mat2Quat(q,np.asarray(rotation,dtype=float).reshape(-1))
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float,position)))
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(float(q[0]),Gf.Vec3d(*map(float,q[1:]))))


def add_collision_prim(stage,path,m,gid,local_pos,local_rot):
    kind=m.geom_type[gid];size=m.geom_size[gid]
    if kind==mujoco.mjtGeom.mjGEOM_BOX:
        shape=UsdGeom.Cube.Define(stage,path);shape.CreateSizeAttr(2.0);prim=shape.GetPrim()
        set_xform(prim,local_pos,local_rot)
        UsdGeom.Xformable(prim).AddScaleOp().Set(Gf.Vec3f(*map(float,size)))
    elif kind==mujoco.mjtGeom.mjGEOM_CYLINDER:
        shape=UsdGeom.Cylinder.Define(stage,path);shape.CreateRadiusAttr(float(size[0]))
        shape.CreateHeightAttr(float(2*size[1]));shape.CreateAxisAttr('Z');prim=shape.GetPrim()
        set_xform(prim,local_pos,local_rot)
    elif kind==mujoco.mjtGeom.mjGEOM_MESH:
        shape=UsdGeom.Mesh.Define(stage,path);mesh=int(m.geom_dataid[gid])
        a,n=int(m.mesh_vertadr[mesh]),int(m.mesh_vertnum[mesh])
        fa,fn=int(m.mesh_faceadr[mesh]),int(m.mesh_facenum[mesh])
        shape.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(m.mesh_vert[a:a+n]))
        shape.CreateFaceVertexCountsAttr([3]*fn)
        shape.CreateFaceVertexIndicesAttr(m.mesh_face[fa:fa+fn].reshape(-1).tolist())
        prim=shape.GetPrim();set_xform(prim,local_pos,local_rot)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('convexHull')
    else:
        raise ValueError((m.geom(gid).name,int(kind)))
    UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
    UsdGeom.Imageable(prim).CreateVisibilityAttr('invisible')
    return prim


def copy_mesh_prim(src_xform_prim,dst_stage,dst_xform_path,local_pos,local_rot):
    dst_xf=UsdGeom.Xform.Define(dst_stage,dst_xform_path)
    set_xform(dst_xf.GetPrim(),local_pos,local_rot)
    # Find child UsdGeom.Mesh exported by MuJoCo USDExporter
    src_mesh_prim=next((c for c in Usd.PrimRange(src_xform_prim) if c.IsA(UsdGeom.Mesh)),None)
    if src_mesh_prim is None:
        raise RuntimeError(f'No UsdGeom.Mesh under {src_xform_prim.GetPath()}')
    src_mesh=UsdGeom.Mesh(src_mesh_prim)
    dst_mesh=UsdGeom.Mesh.Define(dst_stage,dst_xform_path+'/mesh')
    # Preserve any local scale/transform on child mesh relative to its parent xform
    if src_mesh_prim!=src_xform_prim:
        cache=UsdGeom.XformCache()
        rel=cache.GetLocalToWorldTransform(src_mesh_prim)*cache.GetLocalToWorldTransform(src_xform_prim).GetInverse()
        if not np.allclose(np.array(rel),np.eye(4),atol=1e-6):
            UsdGeom.Xformable(dst_mesh.GetPrim()).MakeMatrixXform().Set(rel)
    for attr_name in ['points','faceVertexCounts','faceVertexIndices','normals','subdivisionScheme','doubleSided']:
        a=src_mesh_prim.GetAttribute(attr_name)
        if a and a.HasValue():
            dst_mesh.GetPrim().CreateAttribute(attr_name,a.GetTypeName()).Set(a.Get())
    norm_interp=src_mesh.GetNormalsInterpolation()
    if norm_interp:
        dst_mesh.SetNormalsInterpolation(norm_interp)
    for pv in UsdGeom.PrimvarsAPI(src_mesh_prim).GetPrimvars():
        if pv.HasValue():
            dpv=UsdGeom.PrimvarsAPI(dst_mesh.GetPrim()).CreatePrimvar(pv.GetPrimvarName(),pv.GetTypeName(),pv.GetInterpolation())
            dpv.Set(pv.Get())
            if pv.IsIndexed():
                dpv.SetIndices(pv.GetIndices())
    # Record bound material path so composed stage can bind shared material cleanly
    mat,_=UsdShade.MaterialBindingAPI(src_mesh_prim).ComputeBoundMaterial()
    if not mat:
        mat,_=UsdShade.MaterialBindingAPI(src_xform_prim).ComputeBoundMaterial()
    mat_path=str(mat.GetPath()) if mat else ''
    if mat_path:
        dst_xf.GetPrim().SetCustomDataByKey('mujoco:material_path',mat_path)
    return dst_xf.GetPrim(),mat_path


def main():
    p=argparse.ArgumentParser(description=__doc__);p.parse_args()
    out=ROOT/'export';out.mkdir(exist_ok=True)
    obj_out=out/'objects'
    if obj_out.is_dir():shutil.rmtree(obj_out)
    obj_out.mkdir(parents=True,exist_ok=True)

    catalog=json.loads((ROOT/'assets/objects/catalog.json').read_text())
    m=mujoco.MjModel.from_xml_path(str(ROOT/'scene/hall.xml'));d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    export=SharedTextures(m,output_directory='export',output_directory_root=str(ROOT),max_geom=18000,verbose=False)
    option=mujoco.MjvOption();option.geomgroup[:]=[0,1,1,0,1,1];export.update_scene(d,scene_option=option)
    stage=export.stage;UsdGeom.SetStageMetersPerUnit(stage,1.0);stage.SetTimeCodesPerSecond(1);stage.SetStartTimeCode(0);stage.SetEndTimeCode(0)

    # Map gid -> exported visual xform prim, and invert V on UVs
    gid_to_vis_prim={}
    for geom in export.scene.geoms[:export.scene.ngeom]:
        name=export._get_geom_name(geom);obj=export.geom_refs[name];prim=obj.usd_xform.GetPrim();gid=int(geom.objid)
        for child in Usd.PrimRange(prim):
            pv=UsdGeom.PrimvarsAPI(child).GetPrimvar('UVMap')
            if pv and pv.HasValue():
                uv=np.asarray(pv.Get(),float);uv[:,1]=1-uv[:,1];pv.Set(Vt.Vec2fArray.FromNumpy(uv.astype(np.float32)))
        gid_to_vis_prim[gid]=prim

    # Bake static time samples before extracting object assets
    for prim in stage.Traverse():
        for attr in prim.GetAttributes():
            samples=attr.GetTimeSamples()
            if samples:
                value=attr.Get(Usd.TimeCode(samples[0]));attr.Clear();attr.Set(value)

    # Identify object bodies and build standalone .usdc asset per archetype
    body_to_inst={}
    by_type={}
    for inst in catalog['instances']:
        bid=m.body(inst['body']).id
        body_to_inst[bid]=inst
        by_type.setdefault(inst['asset_type'],[]).append((bid,inst))

    archetype_slots={}
    for atype,members in by_type.items():
        rep_bid,rep_inst=members[0]
        b_pos=d.xpos[rep_bid].copy();b_rot=d.xmat[rep_bid].reshape(3,3).copy()
        asset_path=obj_out/f'{atype}.usdc'
        astage=Usd.Stage.CreateNew(str(asset_path))
        UsdGeom.SetStageUpAxis(astage,UsdGeom.Tokens.z);UsdGeom.SetStageMetersPerUnit(astage,1.0)
        aroot=UsdGeom.Xform.Define(astage,'/Asset')
        Usd.ModelAPI(aroot).SetKind(Kind.Tokens.component)
        aroot.GetPrim().SetAssetInfoByKey('name',atype)
        astage.SetDefaultPrim(aroot.GetPrim())
        UsdGeom.Scope.Define(astage,'/Asset/Visuals')
        UsdGeom.Scope.Define(astage,'/Asset/Collisions')

        vis_gids=[g for g in sorted(gid_to_vis_prim) if m.geom_bodyid[g]==rep_bid]
        col_gids=[g for g in range(m.ngeom) if m.geom_group[g]==3 and m.geom_bodyid[g]==rep_bid]
        vis_materials=[]
        for s_idx,gid in enumerate(vis_gids):
            lpos=b_rot.T@(d.geom_xpos[gid]-b_pos)
            lrot=b_rot.T@d.geom_xmat[gid].reshape(3,3)
            _,mpath=copy_mesh_prim(gid_to_vis_prim[gid],astage,f'/Asset/Visuals/vis_{s_idx:02d}',lpos,lrot)
            vis_materials.append(mpath)
        for s_idx,gid in enumerate(col_gids):
            lpos=b_rot.T@(d.geom_xpos[gid]-b_pos)
            lrot=b_rot.T@d.geom_xmat[gid].reshape(3,3)
            add_collision_prim(astage,f'/Asset/Collisions/col_{s_idx:02d}',m,gid,lpos,lrot)
        astage.GetRootLayer().Save()
        archetype_slots[atype]=(len(vis_gids),len(col_gids),vis_materials)

    # Remove flat visual prims of object instances from main stage, save to disk so relative ./objects/*.usdc
    # references resolve against export/hall.usdc, then author /World/Objects/<id> asset references.
    for gid,prim in list(gid_to_vis_prim.items()):
        if m.geom_bodyid[gid] in body_to_inst:
            stage.RemovePrim(prim.GetPath())

    visual=[]
    collisions=[]
    objects_manifest=[]

    # Architectural visual prims remaining on stage
    for gid,prim in sorted(gid_to_vis_prim.items()):
        if m.geom_bodyid[gid] in body_to_inst:continue
        prim.SetCustomDataByKey('mujoco:name',m.geom(gid).name)
        prim.SetCustomDataByKey('mujoco:group',int(m.geom_group[gid]))
        visual.append(dict(geom=m.geom(gid).name,prim=str(prim.GetPath()),group=int(m.geom_group[gid]),
                           position_m=d.geom_xpos[gid].tolist(),rotation=d.geom_xmat[gid].reshape(3,3).tolist()))

    stage.GetRootLayer().Export(str(out/'hall.usdc'))
    stage=Usd.Stage.Open(str(out/'hall.usdc'))
    UsdGeom.Scope.Define(stage,'/World/Objects')

    # Place every object instance as a USD Reference to ./objects/<atype>.usdc
    for inst in catalog['instances']:
        bid=m.body(inst['body']).id;atype=inst['asset_type'];iid=inst['id']
        obj_path=f'/World/Objects/{iid}'
        oxf=UsdGeom.Xform.Define(stage,obj_path)
        Usd.ModelAPI(oxf).SetKind(Kind.Tokens.component)
        oxf.GetPrim().SetAssetInfoByKey('name',atype)
        oxf.GetPrim().SetAssetInfoByKey('identifier',Sdf.AssetPath(f'./objects/{atype}.usdc'))
        set_xform(oxf.GetPrim(),d.xpos[bid],d.xmat[bid].reshape(3,3))
        oxf.GetPrim().GetReferences().AddReference(f'./objects/{atype}.usdc')

        vis_gids=[g for g in sorted(gid_to_vis_prim) if m.geom_bodyid[g]==bid]
        col_gids=[g for g in range(m.ngeom) if m.geom_group[g]==3 and m.geom_bodyid[g]==bid]
        n_vis,n_col,vis_mats=archetype_slots[atype]
        assert len(vis_gids)==n_vis and len(col_gids)==n_col,(iid,atype,len(vis_gids),n_vis,len(col_gids),n_col)

        for s_idx,(gid,mpath) in enumerate(zip(vis_gids,vis_mats)):
            vpath=f'{obj_path}/Visuals/vis_{s_idx:02d}'
            vprim=stage.GetPrimAtPath(vpath)
            vprim.SetCustomDataByKey('mujoco:name',m.geom(gid).name)
            vprim.SetCustomDataByKey('mujoco:group',int(m.geom_group[gid]))
            if mpath:
                mat=UsdShade.Material(stage.GetPrimAtPath(mpath))
                if mat:
                    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(vpath+'/mesh')).Bind(mat)
            visual.append(dict(geom=m.geom(gid).name,prim=vpath,group=int(m.geom_group[gid]),
                               object_id=iid,asset_type=atype,
                               position_m=d.geom_xpos[gid].tolist(),rotation=d.geom_xmat[gid].reshape(3,3).tolist()))

        for s_idx,gid in enumerate(col_gids):
            cpath=f'{obj_path}/Collisions/col_{s_idx:02d}'
            cprim=stage.GetPrimAtPath(cpath)
            cprim.SetCustomDataByKey('mujoco:name',m.geom(gid).name)
            collisions.append(dict(geom=m.geom(gid).name,prim=cpath,type=int(m.geom_type[gid]),
                                   object_id=iid,asset_type=atype,
                                   position_m=d.geom_xpos[gid].tolist(),rotation=d.geom_xmat[gid].reshape(3,3).tolist(),
                                   mujoco_half_size=m.geom_size[gid].tolist()))

        objects_manifest.append(dict(id=iid,asset_type=atype,prim=obj_path,asset=f'./objects/{atype}.usdc',
                                     position_m=d.xpos[bid].tolist(),yaw_rad=inst['yaw_rad'],
                                     visual_prims=n_vis,collision_prims=n_col))

    # Static architectural colliders (not belonging to an object asset)
    UsdGeom.Scope.Define(stage,'/World/Collision')
    for gid in range(m.ngeom):
        if m.geom_group[gid]!=3 or m.geom_bodyid[gid] in body_to_inst:continue
        name=m.geom(gid).name;path='/World/Collision/'+name
        prim=add_collision_prim(stage,path,m,gid,d.geom_xpos[gid],d.geom_xmat[gid].reshape(3,3))
        prim.SetCustomDataByKey('mujoco:name',name)
        collisions.append(dict(geom=name,prim=path,type=int(m.geom_type[gid]),
                               position_m=d.geom_xpos[gid].tolist(),rotation=d.geom_xmat[gid].reshape(3,3).tolist(),
                               mujoco_half_size=m.geom_size[gid].tolist()))

    physics=UsdPhysics.Scene.Define(stage,'/World/Physics')
    physics.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));physics.CreateGravityMagnitudeAttr(9.81)
    stage.GetRootLayer().Save()
    (out/'geometry.json').write_text(json.dumps(dict(
        schema=2,units='metres',up_axis='Z',source='scene/hall.xml',
        object_assets=[f'./objects/{k}.usdc' for k in sorted(archetype_slots)],
        objects=objects_manifest,visual=visual,collision=collisions,robot_included=False,
        lighting_materials='UsdPreviewSurface and MuJoCo exporter approximation; refined in Isaac Sim.',
        physics_validation='All architectural and modular object assets carry UsdPhysics.CollisionAPI.'
    ),indent=2))
    for name in ['assets','frames']:
        path=out/name
        if path.is_dir() and not any(path.iterdir()):path.rmdir()
    print(json.dumps(dict(file='export/hall.usdc',object_archetypes=len(archetype_slots),
                          object_instances=len(objects_manifest),visual=len(visual),
                          collisions=len(collisions),bytes=(out/'hall.usdc').stat().st_size),indent=2))


if __name__=='__main__':main()
