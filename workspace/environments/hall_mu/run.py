#!/usr/bin/env python3
"""Open and validate the Hall MU with the existing articulated Go2 Walk controller."""
import os
import sys
if 'view' not in sys.argv:os.environ.setdefault('MUJOCO_GL','egl')
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import mujoco
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parent;REPO=ROOT.parents[1]
sys.path.insert(0,str(REPO/'receptionist_mujoco/src/rcpt_mujoco'))
sys.path.insert(0,str(REPO/'src/rcpt_common'))
sys.path.insert(0,str(REPO/'src/rcpt_bringup'))
sys.path.insert(0,str(ROOT/'scripts'))
from rcpt_mujoco.go2_control import Go2Controller,POLICY_SHA256
from view import configure,options


def load():
    m=mujoco.MjModel.from_xml_path(str(ROOT/'scene/hall_go2.xml'));d=mujoco.MjData(m);config=yaml.safe_load((ROOT/'config/go2.yaml').read_text())
    controller=Go2Controller(m,d,REPO/'receptionist_mujoco/src/rcpt_mujoco/policies/go2/walk.pt',config)
    layout=yaml.safe_load((ROOT/'config/layout.yaml').read_text());controller.reset(layout['robot']['spawn'])
    return m,d,controller,config,layout


def ray_cloud(m,d,count=2160):
    rng=np.random.default_rng(20261130);site=m.site('go2_lidar').id;origin=d.site_xpos[site].copy();r=d.site_xmat[site].reshape(3,3)
    # Same hemisphere construction and factory site used by rcpt_mujoco.l1_lidar;
    # this export retains 3D hits before its navigation height/2D projection filter.
    z=(np.arange(count)+rng.random(count))/count;a=rng.uniform(-math.pi,math.pi,count);radial=np.sqrt(1-z*z)
    direction=np.column_stack([radial*np.cos(a),radial*np.sin(a),z])@r.T
    # mj_ray skips zero-alpha geoms. Cast against visible environment geometry;
    # the separately hidden collision proxies are used by physics, not optics.
    hit=np.empty(count,np.int32);distance=np.empty(count);groups=np.array([0,1,0,0,1,0],np.uint8)
    mujoco.mj_multiRay(m,d,origin,direction.reshape(-1),groups,1,int(m.body('base_link').id),hit,distance,count,30)
    robot=m.body_weldid[m.geom_bodyid]!=0;valid=(distance>.05)&(distance<30)&(hit>=0)
    valid&=~robot[np.maximum(hit,0)]
    return origin+direction[valid]*distance[valid,None],dict(rays=count,hits=int(valid.sum()),frame='hall_fitted_Z_up_metres',
        model='Ideal geometric hemisphere from unchanged factory L1 site; not a physical optical/noise or exact scan-pattern model; glass is a collision surface here.')


def environment_contacts(m,d):
    robot=m.body_weldid[m.geom_bodyid]!=0;floor=m.geom('floor').id;feet={m.geom(x).id for x in ['FL','FR','RL','RR']};bad=[]
    for c in d.contact:
        a,b=int(c.geom1),int(c.geom2)
        if c.dist>=-.002:continue
        if robot[a]==robot[b]:continue
        r,e=(a,b) if robot[a] else (b,a)
        if e==floor and r in feet:continue
        bad.append(dict(robot=m.geom(r).name,environment=m.geom(e).name,penetration_m=float(-c.dist)))
    return bad


def validate(output):
    output.mkdir(parents=True,exist_ok=True);started=time.monotonic();m,d,c,cfg,layout=load();model_load=time.monotonic()-started
    sensors={m.sensor(i).name:int(m.sensor_dim[i]) for i in range(m.nsensor)}
    if (m.nq,m.nv,m.nu)!=(19,18,12):raise ValueError('Robot state dimensions changed')
    assert all(x in sensors for x in ['imu_gyro','imu_acc','imu_quat','frame_pos','frame_vel'])
    # Genuine controller/physics runs in several independently reset clear corridors.
    cases=[('stand',layout['robot']['spawn'],[0,0,0],3.),('main_aisle',[17.8,8.3,-math.pi/2],[.22,0,0],6.),
           ('lounge_aisle',[12.8,11.0,math.pi],[.20,0,0],5.),('cafe_approach',[4.6,2.8,math.pi],[.20,0,0],4.)]
    results=[];trace=[]
    for name,start,command,duration in cases:
        c.reset(start);initial=d.qpos[:3].copy();nsteps=round(duration/m.opt.timestep);bad=[];heights=[];tilts=[];begin=time.monotonic()
        for k in range(nsteps):
            # First second stands still, as in the existing controller workflow.
            c.control([0,0,0] if k*m.opt.timestep<1 else command);mujoco.mj_step(m,d)
            if k%10==0:
                mujoco.mj_forward(m,d);contacts=environment_contacts(m,d)
                if contacts and len(bad)<50:bad.extend(contacts)
                heights.append(float(d.qpos[2]));tilts.append(float(d.xmat[c.base_id].reshape(3,3)[2,2]))
                if name=='main_aisle':trace.append(dict(time_s=float(d.time),qpos=d.qpos.tolist(),qvel=d.qvel.tolist()))
            if not np.isfinite(d.qpos).all() or d.qpos[2]<.10:break
        results.append(dict(name=name,start=start,body_velocity_command=command,simulated_seconds=float(d.time),
            elapsed_s=time.monotonic()-begin,displacement_xyz_m=(d.qpos[:3]-initial).tolist(),min_body_height_m=min(heights),min_body_up_dot=min(tilts),
            nonfloor_contact_samples=bad,finite_state=bool(np.isfinite(d.qpos).all()),upright=bool(min(heights)>.15 and min(tilts)>.5),
            gyro_valid=bool(np.isfinite(d.sensordata[m.sensor('imu_gyro').adr[0]:m.sensor('imu_gyro').adr[0]+3]).all())))
        print(name,json.dumps(results[-1]),flush=True)
    c.reset(layout['robot']['spawn']);cloud,ray=ray_cloud(m,d)
    from PIL import Image
    camera_report={}
    with mujoco.Renderer(m,height=360,width=640,max_geom=12000) as renderer:
        before=time.monotonic()
        for _ in range(4):renderer.update_scene(d,camera='go2_front',scene_option=options());rgb=renderer.render()
        camera_report=dict(width=640,height=360,average_render_s=(time.monotonic()-before)/4,mean_rgb=rgb.mean((0,1)).tolist(),pixel_std=float(rgb.std()),calibrated=False)
        Image.fromarray(rgb).save(output/'go2_camera_sensor.png')
    np.savez_compressed(output/'ideal_l1_scan.npz',points=cloud);(output/'walk_trace.json').write_text(json.dumps(trace))
    # Verify copying did not modify robot mesh or policy assets.
    resources=json.loads((ROOT/'scene/model.json').read_text())['robot']['meshes'];mesh_match={Path(row['file']).name:hashlib.sha256((REPO/row['file']).read_bytes()).hexdigest()==row['sha256'] for row in resources}
    report=dict(mujoco=mujoco.__version__,model_load_and_controller_s=model_load,geoms=m.ngeom,bodies=m.nbody,meshes=m.nmesh,textures=m.ntex,
        qpos=m.nq,qvel=m.nv,actuators=m.nu,sensors=sensors,policy_sha256=hashlib.sha256((REPO/'receptionist_mujoco/src/rcpt_mujoco/policies/go2/walk.pt').read_bytes()).hexdigest(),
        expected_policy_sha256=POLICY_SHA256,robot_mesh_hashes_match=mesh_match,cases=results,camera=camera_report,lidar=ray,
        wall_seconds=time.monotonic()-started,calibration_warning=layout['robot']['camera_note'])
    report['passed']=all(x['upright'] and x['finite_state'] and not x['nonfloor_contact_samples'] for x in results) and all(mesh_match.values()) and camera_report['pixel_std']>10 and ray['hits']>100
    (output/'validation.json').write_text(json.dumps(report,indent=2));print('VALIDATED',report['passed'],'report',output/'validation.json',flush=True)
    return report['passed']


def load_g1_session(asset_root):
    from g1 import load_g1

    layout = yaml.safe_load((ROOT/'config/layout.yaml').read_text())
    return load_g1(asset_root.resolve(), layout['robot']['spawn']), layout


def validate_g1(output, asset_root):
    world, layout = load_g1_session(asset_root)
    spawn = np.asarray(layout['robot']['spawn'])
    steps = round(6. / world.dt)
    for step in range(steps):
        world.step((0., 0., 0.) if step * world.dt < 1. else (.25, 0., 0.))
    delta = world.data.qpos[:2] - spawn[:2]
    distance = float(delta @ [math.cos(spawn[2]), math.sin(spawn[2])])
    report = dict(robot='g1', simulated_seconds=float(world.data.time), forward_m=distance,
                  pelvis_height_m=float(world.data.qpos[2]))
    report['passed'] = bool(np.isfinite(world.data.qpos).all() and distance > .15)
    output.mkdir(parents=True, exist_ok=True)
    (output/'validation_g1.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)
    return report['passed']


def view(fast=False, robot='go2', g1_root=None, game_controls=False):
    # GUI uses the desktop OpenGL context. No ROS, DDS, SDK, network or robot access.
    if robot == 'g1':
        world, layout = load_g1_session(g1_root)
        m, d = world.model, world.data
        reset_pose = world.reset

        def advance(velocity):
            world.step(tuple(velocity))
            world.step(tuple(velocity))
    else:
        m, d, controller, _, layout = load()
        reset_pose = controller.reset

        def advance(velocity):
            for _ in range(round(.02 / m.opt.timestep)):
                controller.control(velocity)
                mujoco.mj_step(m, d)

    if game_controls:
        from rcpt_mujoco.game_viewer import drive_viewer

        def restart():
            reset_pose(layout['robot']['spawn'])

        return drive_viewer(m, d, advance, restart, robot, fast)

    from mujoco import viewer as mujoco_viewer

    command=np.zeros(3);mode=[0];paused=[False];reset=[False];fast_mode=[fast]
    def key(code):
        actions={ord('W'):[.25,0,0],ord('S'):[-.20,0,0],ord('A'):[0,.20,0],ord('D'):[0,-.20,0],ord('Q'):[0,0,.4],ord('E'):[0,0,-.4]}
        # MuJoCo 3.3.7 forwards GLFW_PRESS only (not releases/repeats). Commands
        # therefore latch until the next key/Space; holding a key is not polled.
        if code in actions:command[:]=actions[code]
        elif code==32:command[:]=0
        elif code==ord('C'):mode[0]=(mode[0]+1)%3
        elif code==ord('P'):paused[0]=not paused[0];command[:]=0
        elif code==ord('R'):reset[0]=True
        elif code==ord('B'):fast_mode[0]=not fast_mode[0]
    print('W/S avanzar/retroceder · A/D lateral · Q/E girar · Espacio parar · C cámara · P pausa · R reiniciar · B calidad/rápido',flush=True)
    with mujoco_viewer.launch_passive(m,d,key_callback=key) as viewer:
        with viewer.lock():viewer.opt.geomgroup[:]=[0,1,1,0,1,1]
        last_mode=-1
        while viewer.is_running():
            start=time.monotonic()
            if reset[0]:reset_pose(layout['robot']['spawn']);command[:]=0;reset[0]=False
            with viewer.lock():
                if mode[0]!=last_mode:
                    viewer.cam.type=mujoco.mjtCamera.mjCAMERA_FIXED;viewer.cam.fixedcamid=m.camera(['hall_front',f'{robot}_front','hall_overview'][mode[0]]).id
                    viewer.opt.geomgroup[4]=0 if mode[0]==2 else 1;viewer.opt.geomgroup[5]=0 if mode[0]==2 else 1;last_mode=mode[0]
                for flag in [mujoco.mjtRndFlag.mjRND_SHADOW,mujoco.mjtRndFlag.mjRND_REFLECTION]:viewer.user_scn.flags[flag]=not fast_mode[0]
            velocity=command.copy()
            if not paused[0]:
                advance(velocity)
            viewer.sync();remaining=.02-(time.monotonic()-start)
            if remaining>0:time.sleep(remaining)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['view', 'validate'])
    p.add_argument('--robot', choices=['g1', 'go2'], default='go2')
    p.add_argument('--g1-root', type=Path, default=REPO/'receptionist_mujoco/assets/unitree_rl_gym')
    p.add_argument('--output', type=Path, default=ROOT/'outputs/validation')
    p.add_argument('--fast', action='store_true', help='Disable visual shadows and reflections in the viewer')
    p.add_argument('--game-controls', action='store_true', help='Drive with held arrow keys and a chase camera')
    a = p.parse_args()
    if a.game_controls and a.action != 'view':
        p.error('--game-controls requires the interactive viewer')
    if a.action == 'view':
        view(a.fast, a.robot, a.g1_root, a.game_controls)
    elif a.robot == 'g1':
        if not validate_g1(a.output.resolve(), a.g1_root):
            raise SystemExit(1)
    elif not validate(a.output.resolve()):
        raise SystemExit(1)


if __name__=='__main__':main()
