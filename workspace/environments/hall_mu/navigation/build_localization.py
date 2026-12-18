#!/usr/bin/env python3
"""Build height-consistent AMCL maps without changing navigation maps or geometry.

These are surveyed-model priors, not live simulator measurements. Both engines
consume the same generated assets. Convex collider projections approximate a
2D scan model; their mismatch is measured separately by the evaluation tools.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from PIL import Image,ImageDraw
import yaml

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
sys.path[:0]=[str(HERE),str(ROOT/'src/rcpt_common')]
from prepare import HALL,SIZE,ORIGIN,RESOLUTION,cell,hull,vertices
from rcpt_common.simulation_sensors import Lidar,Mid360Lidar


def clipped_projection(points,edges,low,high):
    points=np.asarray(points)
    inside=points[(points[:,2]>=low)&(points[:,2]<=high),:2]
    parts=[inside]
    a,b=points[edges[:,0]],points[edges[:,1]]
    for level in (low,high):
        crosses=((a[:,2]<level)&(b[:,2]>level))|((b[:,2]<level)&(a[:,2]>level))
        aa,bb=a[crosses],b[crosses]
        if len(aa):parts.append((aa+(level-aa[:,2,None])/(bb[:,2,None]-aa[:,2,None])*(bb-aa))[:,:2])
    return hull(np.concatenate(parts))


def edges_for(model,index):
    kind=model.geom_type[index]
    if kind==mujoco.mjtGeom.mjGEOM_BOX:
        return np.array([(a,b) for a in range(8) for b in range(a+1,8) if (a^b) in (1,2,4)])
    if kind==mujoco.mjtGeom.mjGEOM_CYLINDER:
        return np.array([(2*j+z,2*((j+1)%64)+z) for j in range(64) for z in (0,1)]+[(2*j,2*j+1) for j in range(64)])
    if kind==mujoco.mjtGeom.mjGEOM_MESH:
        mesh=int(model.geom_dataid[index]);start=int(model.mesh_faceadr[mesh]);count=int(model.mesh_facenum[mesh])
        faces=model.mesh_face[start:start+count]
        return np.unique(np.sort(np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[0,2]]]),axis=1),axis=0)
    raise ValueError('Unsupported collider: '+str(model.geom(index).name))


def build(output,robot):
    sensor=Lidar if robot=='go2' else Mid360Lidar
    low,high=sensor.localization_heights
    layout=yaml.safe_load((HALL/'config/layout.yaml').read_text())
    model=mujoco.MjModel.from_xml_path(str(HALL/'scene/hall.xml'));data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    image=Image.new('L',SIZE,0);draw=ImageDraw.Draw(image);envelope=layout['envelope']
    draw.rectangle([cell((envelope['xmin'],envelope['ymax'])),cell((envelope['xmax'],envelope['ymin']))],fill=254)
    recess=layout['reception_recess']
    draw.rectangle([cell((envelope['xmax'],recess['y'][1])),cell((recess['back_x'],recess['y'][0]))],fill=254)
    used=[]
    for i in range(model.ngeom):
        if model.geom_group[i]!=3 or model.geom(i).name=='floor':continue
        points=vertices(model,data,i)
        if points[:,2].max()<low or points[:,2].min()>high:continue
        polygon=clipped_projection(points,edges_for(model,i),low,high)
        if len(polygon)<3:continue
        draw.polygon([cell(p) for p in polygon],fill=0);used.append(model.geom(i).name)
    output.mkdir(parents=True,exist_ok=True)
    image.save(output/(robot+'.pgm'))
    params=dict(image=robot+'.pgm',resolution=RESOLUTION,origin=[*ORIGIN,0.],negate=0,occupied_thresh=.65,free_thresh=.196,mode='trinary')
    (output/(robot+'.yaml')).write_text(yaml.safe_dump(params,sort_keys=False))
    sources=json.loads((HERE/'map.json').read_text())['source_files']
    metadata=dict(robot=robot,frame='hall_fitted_Z_up_metres',height_band_m=[low,high],resolution_m=RESOLUTION,
        source='offline static collider survey; no live pose input',colliders=used,source_files=sources,
        navigation_map_sha256=hashlib.sha256((HERE/'map.pgm').read_bytes()).hexdigest(),
        image_sha256=hashlib.sha256((output/(robot+'.pgm')).read_bytes()).hexdigest(),
        assumptions=['convex height-clipped collider projection','nominal sensor mounting','no live dynamic objects'])
    (output/(robot+'.json')).write_text(json.dumps(metadata,indent=2)+'\n')
    print(robot,len(used),'colliders, height band',low,high,'->',output/(robot+'.yaml'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'src/rcpt_bringup/maps/hall_mu_localization')
    parser.add_argument('--robot',choices=('go2','g1','all'),default='go2')
    args=parser.parse_args()
    robots=('go2','g1') if args.robot=='all' else (args.robot,)
    for robot in robots:build(args.output,robot)


if __name__=='__main__':main()
