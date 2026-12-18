"""A LiDAR's own housing must not erase the environment behind it."""
import mujoco
import numpy as np

from rcpt_mujoco.world import MujocoWorld


def test_environment_rays_see_wall_through_own_housing_without_changing_physics():
    model=mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
      <geom name="wall" type="box" pos="3 0 0" size=".1 1 1" group="5"/>
      <body name="robot"><freejoint/>
        <geom name="housing" type="sphere" size=".04" group="5"/>
      </body></worldbody></mujoco>''')
    world=MujocoWorld.__new__(MujocoWorld)
    world.model=model;world.data=mujoco.MjData(model)
    mujoco.mj_forward(model,world.data)
    world._robot_geoms={int(model.geom('housing').id)}
    world._ray_groups=np.array([0,0,0,0,0,1],dtype=np.uint8)
    ids=np.empty(1,dtype=np.int32);distance=np.empty(1)
    origin=np.zeros(3);direction=np.array([[1.,0.,0.]])
    original={key:getattr(model,key).copy() for key in ('geom_group','geom_contype','geom_conaffinity','body_mass')}
    qpos=world.data.qpos.copy()
    world.raycast(origin,direction,ids,distance,10.)
    assert ids[0]==model.geom('housing').id
    assert distance[0]<.05
    world.raycast(origin,direction,ids,distance,10.,exclude_robot=True)
    assert ids[0]==model.geom('wall').id
    np.testing.assert_allclose(distance,[2.9])
    for key,value in original.items():np.testing.assert_array_equal(getattr(model,key),value)
    np.testing.assert_array_equal(world.data.qpos,qpos)


def test_sensor_aperture_keeps_limb_occlusion_and_does_not_change_physics():
    model=mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
      <geom name="wall" type="box" pos="3 0 0" size=".1 1 1" group="5"/>
      <body name="robot"><freejoint/>
        <geom name="head_link" type="sphere" size=".06" group="3" rgba="1 1 1 0"/>
        <geom name="limb" type="sphere" pos="1 0 0" size=".1" group="3" rgba="1 1 1 0"/>
        <geom name="visual" type="sphere" pos="0 1 0" size=".1" contype="0" conaffinity="0" group="3"/>
      </body></worldbody></mujoco>''')
    world=MujocoWorld.__new__(MujocoWorld);world.model=model;world.data=mujoco.MjData(model)
    mujoco.mj_forward(model,world.data)
    world._robot_geoms={int(model.geom(n).id) for n in ('head_link','limb','visual')}
    world._ray_groups=np.array([0,0,0,0,0,1],dtype=np.uint8)
    saved={key:getattr(model,key).copy() for key in ('geom_group','geom_matid','geom_rgba','geom_contype','geom_conaffinity','body_mass')}
    ids=np.empty(1,dtype=np.int32);distance=np.empty(1)
    world.sensor_raycast(np.zeros(3),np.array([[1.,0.,0.]]),ids,distance,10.,'g1')
    assert ids[0]==model.geom('limb').id and distance[0]==-1.
    assert world.sensor_occlusion['aperture_requeries']==1
    # Looking away from the limb sees the same wall, not the closed head proxy.
    direction=np.array([[1.,.5,0.]]);direction/=np.linalg.norm(direction)
    world.sensor_raycast(np.zeros(3),direction,ids,distance,10.,'g1')
    # This wall is only 2m wide; this ray misses it after leaving the head.
    assert ids[0]!=model.geom('head_link').id
    for key,value in saved.items():np.testing.assert_array_equal(getattr(model,key),value)


def test_aperture_does_not_skip_large_housing_or_unknown_body():
    from rcpt_common.sensor_occlusion import aperture_hit
    assert aperture_hit('g1','/pelvis/head_link',.05)
    assert aperture_hit('g1','/World/G1/pelvis/shape_2843',.07)
    assert not aperture_hit('g1','/World/G1/pelvis/shape_2839',.07)
    assert not aperture_hit('g1','/World/G1/pelvis/shape_2845',.07)
    assert not aperture_hit('g1','/pelvis/head_link',.2)
    assert not aperture_hit('g1','/torso',.05)
    assert aperture_hit('go2','/base/collisions/base_1',.03)
    assert aperture_hit('go2','/World/Go2/Head_lower/collisions/mesh_0',.047)
    assert not aperture_hit('go2','/World/Go2/base/collisions/mesh_0',.03)
    assert not aperture_hit('go2','/World/Go2/FL_calf/collisions/mesh_0',.03)


def test_full_3d_sensor_sees_invisible_floor_outside_legacy_scan_group():
    model=mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
      <geom name="floor" type="plane" size="3 3 .1" group="0" rgba="1 1 1 0"/>
      <geom name="visual" type="box" pos="0 0 .1" size="1 1 .01" contype="0" conaffinity="0"/>
      </worldbody></mujoco>''')
    world=MujocoWorld.__new__(MujocoWorld);world.model=model;world.data=mujoco.MjData(model);world._robot_geoms=set()
    mujoco.mj_forward(model,world.data)
    world._ray_groups=np.array([0,0,0,0,0,1],np.uint8)
    saved={k:getattr(model,k).copy() for k in ('geom_group','geom_rgba','geom_matid')}
    ids=np.empty(1,np.int32);distance=np.empty(1)
    world.sensor_raycast(np.array([0.,0.,.3]),np.array([[0.,0.,-1.]]),ids,distance,10.,'go2')
    assert ids[0]==model.geom('floor').id
    np.testing.assert_allclose(distance,[.3])
    for key,value in saved.items():np.testing.assert_array_equal(getattr(model,key),value)
