"""Hall-local map/target contracts and unchanged-robot compatibility checks."""
from pathlib import Path
import json
import math
import sys

import mujoco
import numpy as np
import yaml
from PIL import Image

HERE=Path(__file__).resolve().parent;HALL=HERE.parent;REPO=HALL.parents[1]
sys.path.insert(0,str(HERE))
sys.path.insert(0,str(HALL))
sys.path.insert(0,str(REPO/'receptionist_mujoco/src/rcpt_mujoco'))
for package in ['rcpt_common','rcpt_nlu','rcpt_safety','rcpt_dialogue']:
    sys.path.insert(0,str(REPO/'src'/package))
from prepare import compatible_scene,cell
from rcpt_common.floor_map import load_floor_map
from rcpt_nlu.backends import RuleBackend
from rcpt_safety.validator import validate
from rcpt_dialogue.context import DestinationContext,Question,Resolution


def test_phrases_two_restrooms_and_existing_confirmation():
    floor=load_floor_map(HERE/'places.yaml');backend=RuleBackend(floor.ambiguities)
    texts={'reception':['Ve a recepción.'], 'restroom':['Quiero ir al baño.','Necesito ir al baño.','Llévame al baño.'],
           'cafeteria':['Llévame a la cafetería.'],
           'vending_machines':['Quiero ir a las máquinas expendedoras.'],
           'main_entrance':['Ve a la entrada general.'],'parking_entrance':['Ve a la entrada del parking.']}
    for place,requests in texts.items():
        for text in requests:
            result=json.loads(backend.infer(text,list(floor.aliases)))
            verdict=validate(result['action'],result['destination'],floor,list(texts))
            assert (verdict.action,verdict.destination)==('escort',place),(text,result)
    assert len(floor.candidates['restroom'])==2
    result=json.loads(backend.infer('Vete a la entrada.',list(floor.aliases)))
    assert result['action']=='clarify_escort'
    context=DestinationContext(floor)
    assert isinstance(context.handle(result['action'],result['destination'],'Vete a la entrada.','es',0),Question)
    resolved=context.handle('answer','','A la del parking.','es',1)
    assert isinstance(resolved,Resolution) and (resolved.action,resolved.place)==('escort','parking_entrance')
    for text in ['Tengo hambre.','Quiero comer algo.','Quiero beber algo.','Quiero un café.']:
        result=json.loads(backend.infer(text,list(floor.aliases)))
        assert result['action']=='clarify_escort' and floor.resolve_group(result['destination'])=='food_area'
    result=json.loads(backend.infer('Vete al laboratorio de química.',list(floor.aliases)))
    assert result['action']=='unknown_place'


def test_targets_map_origin_and_grid_are_consistent():
    from prepare import ORIGIN
    floor=load_floor_map(HERE/'places.yaml');pixels=np.array(Image.open(HERE/'map.pgm'))
    params=yaml.safe_load((HERE/'map.yaml').read_text());np.testing.assert_allclose(params['origin'],[*ORIGIN,0.])
    for poses in floor.candidates.values():
        for pose in poses.values():
            c,r=cell(pose[:2]);assert pixels[r,c]==254
            assert floor.is_free(c//2,r//2)
            assert np.min(pixels[r-9:r+10,c-9:c+10])>200
    assert 'goals' not in yaml.safe_load((HERE/'places.yaml').read_text())


def test_isaac_navigation_bundle_matches_hall():
    isaac = REPO / 'receptionist_IsaacSim/hall_mu'
    for name in ('map.yaml', 'map.pgm', 'places.yaml', 'site.yaml'):
        assert (isaac / 'navigation' / name).read_bytes() == (HERE / name).read_bytes()
    assert (isaac / 'config/destinations.yaml').read_bytes() == (HALL / 'config/destinations.yaml').read_bytes()
    assert load_floor_map(isaac / 'navigation/places.yaml').candidates == load_floor_map(HERE / 'places.yaml').candidates


def test_path_ranking_ignores_unreachable_and_uses_path_length():
    sys.path.insert(0,str(REPO/'src/rcpt_robot_interface'))
    from rcpt_robot_interface.nav_goal import shortest_reachable,goal_candidates
    floor=load_floor_map(HERE/'places.yaml')
    assert len(goal_candidates(floor,'baño'))==2
    assert shortest_reachable({'euclidean_near':18.,'other':9.})=='other'
    assert shortest_reachable({'sofa_side':None,'wc_sign_side':12.})=='wc_sign_side'
    assert shortest_reachable({'sofa_side':None,'wc_sign_side':None}) is None


def test_common_isaac_mujoco_frame():
    from pxr import Usd,UsdGeom
    a=Usd.Stage.Open(str(HALL/'export/hall.usdc'))
    b=Usd.Stage.Open(str(REPO/'receptionist_IsaacSim/hall_mu/hall.usdc'))
    for stage in [a,b]:
        assert UsdGeom.GetStageUpAxis(stage)=='Z' and UsdGeom.GetStageMetersPerUnit(stage)==1
        np.testing.assert_array_equal(np.array(UsdGeom.Xformable(stage.GetPrimAtPath('/World')).ComputeLocalToWorldTransform(Usd.TimeCode.Default())),np.eye(4))
    cache_a=UsdGeom.XformCache();cache_b=UsdGeom.XformCache();checked=0
    for row in json.loads((HALL/'export/geometry.json').read_text())['collision']:
        pa=a.GetPrimAtPath(row['prim']);pb=b.GetPrimAtPath(row['prim'])
        if pa and pb:
            np.testing.assert_allclose(np.array(cache_a.GetLocalToWorldTransform(pa)),np.array(cache_b.GetLocalToWorldTransform(pb)),atol=1e-6)
            checked+=1
    assert checked>50


def test_runtime_copy_keeps_visuals_physics_and_robot(tmp_path):
    original=mujoco.MjModel.from_xml_path(str(HALL/'scene/hall_go2.xml'))
    adapted=mujoco.MjModel.from_xml_path(str(compatible_scene(tmp_path)))
    assert (adapted.nq,adapted.nv,adapted.nu,adapted.nsensor)==(original.nq,original.nv,original.nu,original.nsensor)
    a=mujoco.MjData(original);b=mujoco.MjData(adapted);mujoco.mj_forward(original,a);mujoco.mj_forward(adapted,b)
    for i in range(original.ngeom):
        name=original.geom(i).name
        j=adapted.geom(name).id if name else i
        for field in ['geom_size','geom_rgba','geom_contype','geom_conaffinity','geom_friction']:
            np.testing.assert_array_equal(getattr(original,field)[i],getattr(adapted,field)[j])
        np.testing.assert_array_equal(a.geom_xpos[i],b.geom_xpos[j]);np.testing.assert_array_equal(a.geom_xmat[i],b.geom_xmat[j])
    np.testing.assert_array_equal(original.body_mass,adapted.body_mass[:-1])


def test_unchanged_controller_stands_at_every_goal_without_obstacle_contacts():
    from rcpt_mujoco.go2_control import Go2Controller
    from run import environment_contacts
    m=mujoco.MjModel.from_xml_path(str(HALL/'scene/hall_go2.xml'));d=mujoco.MjData(m)
    config=yaml.safe_load((HALL/'config/go2.yaml').read_text());policy=REPO/'receptionist_mujoco/src/rcpt_mujoco/policies/go2/walk.pt'
    controller=Go2Controller(m,d,policy,config)
    for name,pose in [(pid+'/'+name,pose) for pid,poses in load_floor_map(HERE/'places.yaml').candidates.items() for name,pose in poses.items()]:
        controller.reset(pose)
        for k in range(1000):
            controller.control([0,0,0]);mujoco.mj_step(m,d)
            if k%10==0:
                assert not environment_contacts(m,d),name
                assert d.qpos[2]>.2,name
