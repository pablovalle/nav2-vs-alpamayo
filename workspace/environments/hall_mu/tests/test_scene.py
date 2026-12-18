"""Current-only robot, resource and static USD handoff checks."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import sys,json,hashlib,xml.etree.ElementTree as ET
import mujoco
import numpy as np
ROOT=Path(__file__).resolve().parents[1];REPO=ROOT.parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'scripts'))
from view import configure
from run import ray_cloud


def signature(element):
    return element.tag,sorted(element.attrib.items()),[signature(c) for c in element]


def test_original_robot_and_policy():
    share=REPO/'receptionist_mujoco/src/rcpt_mujoco';source=ET.parse(share/'scenes/go2/go2.xml').getroot();target=ET.parse(ROOT/'scene/robot.xml').getroot()
    for tag in ['default','actuator','sensor','contact']:
        a,b=source.find(tag),target.find(tag);assert (a is None)==(b is None)
        if a is not None:assert signature(a)==signature(b)
    old=source.find('worldbody');new=target.find('worldbody');base=new.find("body[@name='base_link']");original=old.find("body[@name='base_link']")
    for attr in ['pos','quat']:
        if attr in original.attrib:base.set(attr,original.get(attr))
        else:base.attrib.pop(attr,None)
    base.remove(base.find("camera[@name='go2_front']"));assert signature(old)==signature(new)
    for e in target.iter('mesh'):
        p=(ROOT/'assets'/e.get('file')).resolve();assert p==share/'scenes/go2/assets'/p.name and p.is_file()
    model=json.loads((ROOT/'scene/model.json').read_text());assert hashlib.sha256((REPO/model['robot']['policy']).read_bytes()).hexdigest()==model['robot']['policy_sha256']


def test_portable_resources_and_collision_groups():
    for p in (ROOT/'scene').glob('*.xml'):
        for e in ET.parse(p).getroot().iter():
            for k in ['file','meshdir','texturedir']:
                if k in e.attrib:assert not Path(e.get(k)).is_absolute()
    m=mujoco.MjModel.from_xml_path(str(ROOT/'scene/hall_go2.xml'));assert (m.nq,m.nv,m.nu,m.nsensor)==(19,18,12,41)
    static=m.body_weldid[m.geom_bodyid]==0;physical=(m.geom_contype!=0)|(m.geom_conaffinity!=0)
    assert np.all(m.geom_group[static&physical]==3);assert not np.any(physical[m.geom_group==5])
    hall=mujoco.MjModel.from_xml_path(str(ROOT/'scene/hall.xml'));assert hall.nq==0
    mesh_files={p.name for p in (ROOT/'assets/meshes').iterdir()};used={Path(e.get('file')).name for e in ET.parse(ROOT/'scene/meshes.xml').getroot().iter('mesh')};assert mesh_files==used
    for e in ET.parse(ROOT/'scene/materials.xml').getroot().iter('texture'):
        if e.get('file'):assert (ROOT/'assets/textures'/e.get('file')).is_file()


def test_camera_imu_and_lidar():
    m=mujoco.MjModel.from_xml_path(str(ROOT/'scene/hall_go2.xml'));d=mujoco.MjData(m);configure(m,d);points,report=ray_cloud(m,d)
    assert report['hits']>1000 and np.isfinite(points).all() and np.isfinite(d.sensordata).all()
    assert np.allclose(m.site('go2_lidar').pos,[.28945,0,-.046825]);assert m.camera('go2_front').bodyid[0]==m.body('base_link').id


def test_usd_handoff_geometry_and_paths():
    from pxr import Usd,UsdGeom,Sdf
    p=ROOT/'export/hall.usdc';stage=Usd.Stage.Open(str(p));assert stage and UsdGeom.GetStageUpAxis(stage)=='Z' and UsdGeom.GetStageMetersPerUnit(stage)==1
    metadata=json.loads((ROOT/'export/geometry.json').read_text());cache=UsdGeom.XformCache();m=mujoco.MjModel.from_xml_path(str(ROOT/'scene/hall.xml'));d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    assert len(metadata['collision'])==int(np.sum(m.geom_group==3))
    for row in metadata['visual']+metadata['collision']:
        prim=stage.GetPrimAtPath(row['prim']);assert prim
        actual=np.array(cache.GetLocalToWorldTransform(prim).ExtractTranslation());assert np.allclose(actual,row['position_m'],atol=2e-6,rtol=0)
    for prim in stage.Traverse():
        for attr in prim.GetAttributes():
            value=attr.Get()
            if isinstance(value,Sdf.AssetPath) and value.path:
                assert not Path(value.path).is_absolute();assert (p.parent/value.path).resolve().is_file()
