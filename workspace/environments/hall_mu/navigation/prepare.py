"""Derive a Nav2 map and shared FloorMap places from the unchanged hall colliders."""
from pathlib import Path
import argparse
from collections import deque
import hashlib
import json
import math
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFilter
import yaml

HALL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HALL))
RESOLUTION = .05
_LAYOUT = yaml.safe_load((HALL/'config/layout.yaml').read_text())
ORIGIN = (-5.0, math.floor((_LAYOUT['envelope']['ymin']-.5)/.1)*.1)
SIZE = (600, int(math.ceil((_LAYOUT['envelope']['ymax']+.5-ORIGIN[1])/.1))*2)


def hull(points):
    pts = sorted(set(map(tuple, np.asarray(points)[:, :2])))
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    halves = []
    for seq in [pts, pts[::-1]]:
        out = []
        for p in seq:
            while len(out)>1 and cross(out[-2], out[-1], p)<=0:out.pop()
            out.append(p)
        halves.extend(out[:-1])
    return halves


def cell(xy):
    x,y=xy
    return int(math.floor((x-ORIGIN[0])/RESOLUTION)), SIZE[1]-1-int(math.floor((y-ORIGIN[1])/RESOLUTION))


def xy(col, row):
    return (ORIGIN[0]+(col+.5)*RESOLUTION, ORIGIN[1]+(SIZE[1]-row-.5)*RESOLUTION)


def vertices(m, d, i):
    kind=m.geom_type[i];size=m.geom_size[i]
    if kind==mujoco.mjtGeom.mjGEOM_BOX:
        p=np.array([[a,b,c] for a in [-1,1] for b in [-1,1] for c in [-1,1]])*size
    elif kind==mujoco.mjtGeom.mjGEOM_CYLINDER:
        theta=np.arange(64)*math.tau/64
        p=np.array([[size[0]*math.cos(t),size[0]*math.sin(t),z] for t in theta for z in [-size[1],size[1]]])
    elif kind==mujoco.mjtGeom.mjGEOM_MESH:
        mid=int(m.geom_dataid[i]);a=int(m.mesh_vertadr[mid]);n=int(m.mesh_vertnum[mid]);p=m.mesh_vert[a:a+n]
    else:
        raise ValueError(f'Unsupported navigation collider {m.geom(i).name}: {kind}')
    return p@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]


def occupancy():
    layout=yaml.safe_load((HALL/'config/layout.yaml').read_text())
    m=mujoco.MjModel.from_xml_path(str(HALL/'scene/hall.xml'));d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    image=Image.new('L',SIZE,0);draw=ImageDraw.Draw(image);e=layout['envelope']
    draw.rectangle([cell((e['xmin'],e['ymax'])),cell((e['xmax'],e['ymin']))],fill=254)
    recess=layout['reception_recess']
    draw.rectangle([cell((e['xmax'],recess['y'][1])),cell((recess['back_x'],recess['y'][0]))],fill=254)
    used=[]
    for i in range(m.ngeom):
        if m.geom_group[i]!=3 or m.geom(i).name=='floor':continue
        p=vertices(m,d,i)
        if p[:,2].max()<.06 or p[:,2].min()>.70:continue
        polygon=hull(p)
        if len(polygon)<3:continue
        draw.polygon([cell(p) for p in polygon],fill=0);used.append(m.geom(i).name)
    # Conservative square erosion bounds the unchanged Go2 footprint at any yaw.
    safe=np.asarray(image.filter(ImageFilter.MinFilter(21)))>200
    # Connectivity uses the inscribed width, like Nav2's footprint inflation;
    # a circumscribed square would incorrectly seal narrow straight passages.
    travel=np.asarray(image.filter(ImageFilter.MinFilter(11)))>200
    start=layout['robot']['spawn'];c,r=cell(start[:2]);assert safe[r,c], 'Original spawn has insufficient clearance'
    reachable=np.zeros_like(safe);reachable[r,c]=True;queue=deque([(r,c)])
    while queue:
        r,c=queue.popleft()
        for rr,cc in [(r-1,c),(r+1,c),(r,c-1),(r,c+1)]:
            if 0<=rr<SIZE[1] and 0<=cc<SIZE[0] and travel[rr,cc] and not reachable[rr,cc]:
                reachable[rr,cc]=True;queue.append((rr,cc))
    return layout,image,safe,reachable,used


def catalog(layout, reachable, safe):
    r=layout['reception'];pod=layout['wood_pod'];v=layout['vending'];cafe=layout['cafe']
    entries={p['id']:p for p in layout['glazing']['entrances']}
    mean=lambda x:sum(x)/len(x)
    front=(mean(pod['wc_openings'][0]),pod['wall_y'])
    rear=(mean(pod['wc_openings'][0]),pod['rear_wall_y'])
    cafe_anchor=(cafe['counter_x'],cafe['counter_y'][0]+1.)
    vending_anchor=(v['x']+mean(v['depths'])/2,mean(v['y']))
    specs={
      'restroom':dict(aliases=['baño','baños','aseos','aseo','servicios','wc','bathroom','toilets','restrooms','restroom','komun','komunak'],
        names={'en':'the restrooms','es':'baños','es_art':'los','eu':'komun'},
        targets={'sofa_side':(rear,(rear[0],rear[1]+1.45)), 'wc_sign_side':(front,(front[0],front[1]-1.45))}),
      'cafeteria':dict(aliases=['cafetería','cafeteria','kafetegi','kafetegia'],
        selection_aliases=['cafetería','cafeteria','kafetegia','kafetegira'],
        names={'en':'the cafeteria','es':'cafetería','es_art':'la','eu':'kafetegi'},
        targets={'counter_approach':(cafe_anchor,(cafe_anchor[0]-1.05,cafe_anchor[1]))}),
      'vending_machines':dict(aliases=['máquinas expendedoras','máquina expendedora','vending machine','vending machines','vending','salmenta-makina','salmenta-makinak','salmenta-makinetara','makinak','makinetara'],
        selection_aliases=['máquinas','expendedoras','machines','machine','makinak','makinetara'],
        names={'en':'the vending machines','es':'máquinas expendedoras','es_art':'las','eu':'salmenta-makina'},
        targets={'machine_approach':(vending_anchor,(vending_anchor[0]+1.,vending_anchor[1]))}),
      'main_entrance':dict(aliases=['entrada principal','entrada general','puerta principal','main entrance','sarrera nagusi','sarrera nagusia'],
        selection_aliases=['principal','la principal','main','the main one','nagusia','nagusira'],
        names={'en':'the main entrance','es':'entrada principal','es_art':'la','eu':'sarrera nagusi'},
        targets={'door':((entries['main_entry']['center_x'],layout['envelope']['ymin']),
                         (entries['main_entry']['center_x'],layout['envelope']['ymin']+1.7))}),
      'parking_entrance':dict(aliases=['entrada del parking','entrada del aparcamiento','entrada de parking','parking entrance','aparkalekuko sarrera'],
        selection_aliases=['parking','aparcamiento','la del parking','aparkalekukoa','aparkalekukora'],
        names={'en':'the parking entrance','es':'entrada del parking','es_art':'la','eu':'aparkalekuko sarrera'},
        targets={'door':((entries['rear_entry']['center_x'],layout['envelope']['ymax']),
                         (entries['rear_entry']['center_x'],layout['envelope']['ymax']-1.7))}),
      'reception':dict(aliases=['recepción','recepcion','reception desk','harrera'],
        names={'en':'the reception','es':'recepción','es_art':'la','eu':'harrera'},
        targets={'desk':((r['wall_x'],mean(r['opening_y'])),(r['wall_x']-1.6,mean(r['opening_y'])))}),
    }
    rr,cc=np.where(reachable & safe)
    points=np.column_stack([ORIGIN[0]+(cc+.5)*RESOLUTION,ORIGIN[1]+(SIZE[1]-rr-.5)*RESOLUTION])
    places={}
    for pid,spec in specs.items():
        targets={}
        for name,(anchor,preferred) in spec.pop('targets').items():
            dist=np.linalg.norm(points-np.array(preferred),axis=1);pick=int(np.argmin(dist))
            assert dist[pick]<.75,(pid,name,float(dist[pick]))
            point=points[pick];yaw=math.atan2(anchor[1]-point[1],anchor[0]-point[0])
            targets[name]=dict(x=round(float(point[0]),3),y=round(float(point[1]),3),yaw=round(math.degrees(yaw),3),
                reference_xy=list(map(float,anchor)),source='current layout and physical colliders; validated approach pose')
        places[pid]=dict(**spec,goals=targets)
    start=layout['robot']['spawn']
    places['start']=dict(aliases=['punto de inicio'],names={'en':'the starting point','es':'punto de inicio','es_art':'el'},
                        goals={'spawn':dict(x=start[0],y=start[1],yaw=math.degrees(start[2]))})
    return dict(schema=1,frame='hall_fitted_Z_up_metres',units='metres',yaw_unit='degrees',
        simulator_frames={'mujoco':'identity','isaacsim':'identity','physical_robot':'pending map registration'},
        semantic_groups={
            'entrances':dict(members=['main_entrance','parking_entrance'],aliases=['entrada','entrance','sarrera'],
                arrival_radius_m=2.,questions={'es':'¿A la entrada principal o a la del parking?',
                    'en':'The main entrance or the parking entrance?',
                    'eu':'Sarrera nagusira ala aparkalekuko sarrerara joan nahi duzu?'}),
            'food_area':dict(members=['cafeteria','vending_machines'],aliases=['tengo hambre','quiero comer algo','quiero beber algo','quiero un café','tengo sed','comida y bebida',
                'I am hungry','I am thirsty','I want something to eat','I want something to drink','I want a coffee','food area',
                'gose naiz','egarri naiz','zerbait jan nahi dut','zerbait edan nahi dut','kafe bat nahi dut'],
                questions={'es':'¿Prefieres ir a la cafetería o a las máquinas expendedoras?',
                    'en':'Would you prefer the cafeteria or the vending machines?',
                    'eu':'Kafetegira ala salmenta-makinetara joan nahi duzu?'})},places=places)


def compatible_scene(output, g1_root=None, *, objects=(), pedestrians=()):
    """Recursively adapt a disposable copy, including Pablo's modular object includes."""
    entry = HALL / 'scene' / ('hall.xml' if g1_root else 'hall_go2.xml')
    output.mkdir(parents=True,exist_ok=True);done={}
    def copy(source):
        source=source.resolve()
        if source in done:return done[source]
        dest=output/source.relative_to(HALL);done[source]=dest;dest.parent.mkdir(parents=True,exist_ok=True)
        tree=ET.parse(source);root=tree.getroot();compiler=root.find('compiler')
        if compiler is not None:
            compiler.set('meshdir',str(HALL/'assets'));compiler.set('texturedir',str(HALL/'assets/textures'))
        for include in root.iter('include'):
            include.set('file',str(copy(source.parent/include.get('file'))))
        for geom in root.iter('geom'):
            group=geom.get('group')
            if group in ('1','4') or (group=='3' and geom.get('name')!='floor'):geom.set('group','5')
        if source == entry:
            world=ET.SubElement(root,'worldbody');body=ET.SubElement(world,'body',name='obstacle',mocap='true',pos='0 0 -100')
            ET.SubElement(body,'geom',name='obstacle_cylinder',type='cylinder',pos='0 0 .45',size='.8 .45',rgba='.8 .1 .1 1',group='5',contype='1',conaffinity='1')
            if objects:
                from inspect import signature
                from rcpt_mujoco.furniture import add_objects
                from rcpt_mujoco.scene import SCANNABLE_GROUP
                kwargs = {'hall_root': HALL} if 'hall_root' in signature(add_objects).parameters else {}
                add_objects(world, objects, SCANNABLE_GROUP, **kwargs)
            if pedestrians:
                from rcpt_mujoco.pedestrians import add_pedestrians
                add_pedestrians(world, pedestrians)
        tree.write(dest,encoding='utf-8',xml_declaration=True)
        return dest
    scene = copy(entry)
    if g1_root:
        from g1 import compose_g1
        return compose_g1(g1_root, scene.with_name('hall_g1.xml'), scene)
    return scene


def build(output,write_catalog=False):
    output.mkdir(parents=True,exist_ok=True)
    layout,image,safe,reachable,used=occupancy()
    canonical=HALL/'config/destinations.yaml'
    if write_catalog:
        canonical.write_text(yaml.safe_dump(catalog(layout,reachable,safe),sort_keys=False,allow_unicode=True,width=120))
    destinations=yaml.safe_load(canonical.read_text())
    image.save(output/'map.pgm')
    (output/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=RESOLUTION,origin=[*ORIGIN,0.0],negate=0,occupied_thresh=.65,free_thresh=.196,mode='trinary'),sort_keys=False))
    grid=reachable.reshape(SIZE[1]//2,2,SIZE[0]//2,2).all(axis=(1,3))
    for pid,spec in destinations['places'].items():
        for name,pose in spec['goals'].items():
            c,r=cell((pose['x'],pose['y']));assert safe[r,c] and reachable[r,c],(pid,name)
            assert grid[r//2,c//2],(pid,name,'coarse grid')
    import os
    fm=dict(destinations_file=os.path.relpath(canonical,output),resolution_m=.1,start='start',frame=destinations['frame'],
            grid_origin_m=[*ORIGIN,0.0],grid='\n'.join(''.join('.' if f else '#' for f in row) for row in grid)+'\n')
    (output/'places.yaml').write_text(yaml.safe_dump(fm,sort_keys=False,allow_unicode=True,width=120))
    preview=image.convert('RGB').resize((SIZE[0]*2,SIZE[1]*2));draw=ImageDraw.Draw(preview)
    colors=['blue','green','magenta','orange','red','black']
    for (pid,spec),color in zip(destinations['places'].items(),colors):
        for name,pose in spec['goals'].items():
            c,r=cell((pose['x'],pose['y']));x,y=c*2,r*2
            draw.ellipse((x-6,y-6,x+6,y+6),fill=color);draw.text((x+8,y-10),pid+'/'+name,fill=color)
    preview.save(output/'goals.png')
    source_files={str(p.relative_to(HALL)):hashlib.sha256(p.read_bytes()).hexdigest()
                  for folder in ['scene','assets/objects'] for p in sorted((HALL/folder).glob('*.xml'))}
    (output/'map.json').write_text(json.dumps(dict(frame=destinations['frame'],resolution=RESOLUTION,origin=ORIGIN,
        height_band_m=[.06,.70],colliders=used,source_files=source_files,
        source='current compiled physical colliders, not a measured SLAM map',
        localization='existing simulator truth, identity map-to-odom; physical localization is not validated'),indent=2))
    print(json.dumps({pid:spec['goals'] for pid,spec in destinations['places'].items()},indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--write-catalog',action='store_true',help='Explicitly regenerate canonical destinations from the current layout')
    a=p.parse_args();build(a.output.resolve(),a.write_catalog)
