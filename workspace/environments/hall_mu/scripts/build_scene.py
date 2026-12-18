#!/usr/bin/env python3
"""Build the observed hall procedurally; retain source robot and metric provenance."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from geometry import ROOT,Scene,vec,write_xml,chair_shell,write_obj,tub_lounge
import architecture
import fixtures

REPO=ROOT.parents[1]
SHARE=REPO/'receptionist_mujoco/src/rcpt_mujoco'


def material_assets():
    root=ET.Element('mujocoinclude');asset=ET.SubElement(root,'asset')
    ET.SubElement(asset,'texture',name='hm_sky',type='skybox',builtin='gradient',rgb1='.66 .72 .75',rgb2='.90 .92 .92',width='512',height='3072')
    definitions={
        'floor':('floor_tiles',(1,1,1,1),.18,.24,.025), 'oak':('oak_planks',(1,1,1,1),.25,.18,0),
        'table_oak':('table_oak',(1,1,1,1),.35,.42,0),
        'osb':('osb_photo',(1,1,1,1),.10,.10,0),'leather':('leather_burgundy',(1,1,1,1),.38,.30,0),
        'seat_leather':('seat_leather_photo',(1,1,1,1),.28,.25,0),'acoustic':('acoustic_oak',(1,1,1,1),.10,.10,0),
        'plaster':('plaster',(1,1,1,1),.08,.08,0),'concrete':('concrete',(1,1,1,1),.08,.06,0),
        'carpet':('carpet',(1,1,1,1),.03,.03,0),'metal':('brushed_metal',(1,1,1,1),.65,.60,0),
        'cork':('cork',(1,1,1,1),.04,.05,0),'courtyard':('courtyard',(1,1,1,1),.08,.12,0),
        'acrylic':(None,(.65,.78,.84,.12),.8,.8,0),'glass':(None,(.83,.88,.86,.055),.75,.65,0),
        'frame':(None,(.045,.065,.078,1),.4,.45,0),'white':(None,(.91,.92,.89,1),.15,.18,0),
        'chair':(None,(.75,.76,.73,1),.35,.28,0),'black':(None,(.035,.038,.039,1),.24,.3,0),
        'rubber':(None,(.07,.075,.073,1),.03,.03,0),'red':(None,(.55,.025,.035,1),.4,.5,0),
        'yellow':(None,(.92,.66,.015,1),.35,.4,0),'blue':(None,(.02,.11,.51,1),.35,.4,0),
        'green':(None,(.025,.28,.16,1),.35,.4,0),'orange':(None,(1,.24,.025,1),.15,.2,0),'barrier':(None,(.89,.23,.025,1),.08,.1,0),
        'lamp':(None,(1,.95,.77,1),.2,.2,0),'screen':('news_screen',(1,1,1,1),.18,.45,0),
        'fire_sign':('fire_sign_strip',(1,1,1,1),.1,.1,0),'reception_sign':('reception_sign',(1,1,1,1),.05,.05,0),
        'coffee_face':('vending_coffee',(1,1,1,1),.25,.4,0),'drinks_face':('vending_drinks',(1,1,1,1),.3,.5,0),
        'exit':('exit',(1,1,1,1),.05,.05,0),'wc':('wc',(1,1,1,1),.05,.05,0),'aed':('aed',(1,1,1,1),.05,.05,0),
        'mu_banner':('mu_banner',(1,1,1,1),.05,.05,0),'exterior_facade':('exterior_facade',(1,1,1,1),.05,.05,0),
        'exterior_tower':('exterior_tower',(1,1,1,1),.05,.05,0),'reception_window':('reception_window',(1,1,1,1),.12,.15,0),
        'campus_banner':('campus_banner',(1,1,1,1),.03,.03,0),
        'ceiling_panel':('ceiling_panel',(1,1,1,1),.03,.03,0),'ceiling_seam':(None,(.38,.39,.37,1),.03,.03,0),
        'steel_paint':(None,(.79,.80,.77,1),.18,.23,0),'duct':('brushed_metal',(.86,.88,.86,1),.60,.53,0),
        'duct_cap':(None,(.49,.51,.48,1),.40,.30,0),'pipe_red':(None,(.36,.018,.022,1),.30,.40,0),
        'rail_mesh':(None,(.65,.66,.61,1),.22,.25,0),'laminate':('table_laminate',(1,1,1,1),.32,.42,0),
        'piping':(None,(.40,.16,.12,1),.18,.18,0),'pastry':('pastry_display',(1,1,1,1),.12,.18,0),
        'snack_stock':('snack_stock',(1,1,1,1),.15,.2,0),'snack_controls':('snack_controls',(1,1,1,1),.2,.3,0),
        'kitchen_tile':('kitchen_tile',(1,1,1,1),.18,.35,0),'monitor_blue':(None,(.16,.22,.28,1),.1,.2,0),
        'external_window':(None,(.23,.29,.30,1),.35,.35,0),'pale_steel':(None,(.67,.73,.46,1),.15,.2,0),
        'gravel':('gravel',(1,1,1,1),.01,.01,0),'brick':('brick_reference',(1,1,1,1),.06,.08,0),
        'parking_horizon':('parking_horizon',(1,1,1,1),.02,.02,0),'pedestrian_horizon':('pedestrian_horizon',(1,1,1,1),.02,.02,0),
        'corten':(None,(.27,.23,.20,1),.05,.05,0),'academic_elevation':('academic_elevation',(1,1,1,1),.03,.05,0),
        'wc_tile':('kitchen_tile',(.34,.36,.35,1),.12,.25,0),
        'wc_timber':('wc_timber',(1,1,1,1),.15,.18,0)}
    definitions.update({name:(name,(1,1,1,1),.06,.08,0) for name in ['recess_display','recess_directory','collection_label','cabinet_hose_icon','cabinet_extinguisher_icon']})
    definitions['asphalt']=('asphalt',(1,1,1,1),.02,.04,0)
    definitions['recess_floor']=('floor_tiles',(1,1,1,1),.18,.24,.025)
    definitions['shutter_metal']=('shutter_profile',(1,1,1,1),.22,.35,0)
    definitions['wc']=('wc_flag',(1,1,1,1),.12,.15,0)
    definitions['leather']=('leather_burgundy',(1,1,1,1),.24,.24,0)
    definitions['piping']=(None,(.34,.16,.14,1),.12,.15,0)
    for obsolete in ['exterior_facade','exterior_tower','drinks_face','academic_elevation','parking_horizon','pedestrian_horizon']:definitions.pop(obsolete)
    for name,(texture,color,specular,shine,reflect) in definitions.items():
        attrs=dict(name='hm_'+name,rgba=vec(color),specular=str(specular),shininess=str(shine),reflectance=str(reflect))
        if texture:
            texture_name='hm_tex_'+texture
            if asset.find(f"texture[@name='{texture_name}']") is None:ET.SubElement(asset,'texture',name=texture_name,type='2d',file=texture+'.png')
            attrs.update(texture=texture_name,texrepeat='1 1',texuniform='false')
        if name in ['lamp','orange','screen','exit']:attrs['emission']='.6' if name!='orange' else '.4'
        if name=='floor':attrs.update(texuniform='true',texrepeat='.833333333 .833333333')
        if name in ['parking_horizon','pedestrian_horizon']:attrs['emission']='.25'
        ET.SubElement(asset,'material',**attrs)
    write_xml(ROOT/'scene/materials.xml',root)


def face_x(x,y0,y1,z0,z1):return [[x,y1,z0],[x,y0,z0],[x,y0,z1],[x,y1,z1]]
def face_y(y,x0,x1,z0,z1):return [[x0,y,z0],[x1,y,z0],[x1,y,z1],[x0,y,z1]]


def finish_x(s,module,name,x,y0,y1,z0,z1,mat,scale=(1,1)):
    s.quad(module,name,face_x(x,y0,y1,z0,z1),mat,repeat=((y1-y0)/scale[0],(z1-z0)/scale[1]))


def finish_y(s,module,name,y,x0,x1,z0,z1,mat,scale=(1,1)):
    s.quad(module,name,face_y(y,x0,x1,z0,z1),mat,repeat=((x1-x0)/scale[0],(z1-z0)/scale[1]))


def floor(s,layout):
    e=layout['envelope'];x0,x1,y0,y1=e['xmin'],e['xmax'],e['ymin'],e['ymax']
    # Geom 'floor' keeps the robot-world convention and a finite physical slab.
    ET.SubElement(s.world('collision'),'geom',name='floor',type='box',pos=vec([(x0+x1)/2,(y0+y1)/2,-.05]),size=vec([(x1-x0)/2,(y1-y0)/2,.05]),**s.collision_attrs())
    ET.SubElement(s.world('architecture'),'geom',name='hm_tile_floor',type='plane',pos=vec([(x0+x1)/2,(y0+y1)/2,.001]),size=vec([(x1-x0)/2,(y1-y0)/2,.01]),material='hm_floor',contype='0',conaffinity='0',group='1')
    _, stair_front, stair_y0, stair_y1 = layout['bleachers']['bounds']
    patches = {
        'timber_cafe_floor': layout['floor']['timber_patch'],
        'timber_stair_landing': (stair_front, layout['floor']['bleacher_landing_x'], stair_y0, stair_y1),
    }
    for name, (a, b, c, d) in patches.items():
        s.quad('architecture',name,[[a,c,.002],[b,c,.002],[b,d,.002],[a,d,.002]],'oak',
               repeat=((b-a)/2.4,(d-c)/1.2))
    # Flush square utility covers, present in the reference floor.
    for x,y in [(13,8),(9,10.7),(6,1.9),(2.3,4.1)]:
        s.box('details','floor_service_frame',[x,y,.002],[.20,.20,.003],'metal',collision=False)
        s.box('details','floor_service_cover',[x,y,.004],[.175,.175,.002],'floor',collision=False)
    for entry in layout['glazing']['entrances']:
        y=y0+1.1 if entry['side']=='low_y' else y1-1.1;x=entry['center_x'];w=entry['width']+.2
        s.box('details',entry['id']+'_mat',[x,y,.005],[w,2,.008],'carpet',collision=False)
        for sign in [-1,1]:
            yy=y+sign*1.03
            for xx in np.arange(x-w/2,x+w/2,.045):s.box('details','mat_aluminium_grille',[xx,yy,.009],[.019,.15,.009],'metal',collision=False)


def glazing(s,layout):
    e=layout['envelope'];g=layout['glazing'];x0,x1,y0,y1=e['xmin'],e['xmax'],e['ymin'],e['ymax'];spacing=g['mullion_spacing']
    for side,y in [('low_y',y0),('high_y',y1)]:
        pier=g['parking_fire_pier'] if side=='high_y' else None
        pier_start=pier['start_x'] if pier else x1
        if pier:
            s.box('architecture','parking_fire_pier',[(pier_start+x1)/2,y,pier['height']/2],
                  [x1-pier_start,.18,pier['height']],'white')
        entries=[v for v in g['entrances'] if v['side']==side]
        cuts=sorted(set([float(x0),float(x1),pier_start,*np.arange(x0,x1,spacing),*[v for d in entries for v in [d['center_x']-d['width']/2,d['center_x']+d['width']/2]]]))
        for a,b in zip(cuts[:-1],cuts[1:]):
            center=(a+b)/2;height=e['ceiling_z'] if center<e['atrium_x'] else e['atrium_roof_z']
            in_door=any(abs(center-d['center_x'])<d['width']/2 for d in entries)
            on_pier=center>=pier_start
            zstart=pier['height'] if on_pier else g['door_height']+.15 if in_door else .12
            s.box('glazing','glass',[(a+b)/2,y,(height+zstart)/2],[b-a-.06,.025,height-zstart],'glass')
            mullion_start=zstart if in_door or on_pier else 0
            s.box('glazing','mullion',[a,y,(height+mullion_start)/2],[.065,.095,height-mullion_start],'frame')
            if not on_pier:
                s.box('glazing','base_rail',[(a+b)/2,y,.055],[b-a,.12,.11],'frame')
        for z in [*g['transoms'],.08]:
            end=pier_start if pier and z<pier['height'] else x1
            start=x0 if z<e['ceiling_z'] else e['atrium_x']
            s.box('glazing','transom',[(start+end)/2,y,z],[end-start,.11,.065],'frame',collision=False)
        for d in entries:
            w=d['width']/d['leaves'];left=d['center_x']-d['width']/2
            for i in range(d['leaves']):
                x=left+(i+.5)*w;h=g['door_height'];s.box('glazing',d['id']+'_door_glass',[x,y,h/2],[w-.07,.035,h-.10],'glass')
                for xx in [x-w/2,x+w/2]:s.box('glazing','door_stile',[xx,y,h/2],[.065,.12,h],'frame')
                for z in [.06,h]:s.box('glazing','door_rail',[x,y,z],[w,.12,.08],'frame')
                inward=1 if side=='low_y' else -1
                s.cylinder('details','door_pull',[x+w*.30,y+inward*.10,.85],[x+w*.30,y+inward*.10,1.48],.016,'metal')
                for z in [.87,1.46]:s.cylinder('details','handle_bracket',[x+w*.30,y,z],[x+w*.30,y+inward*.10,z],.012,'metal',collision=False)
            s.box('details','exit_sign',[d['center_x'],y+( .07 if side=='low_y' else -.07),h+.28],[.58,.025,.30],'exit',collision=False)
            if side=='low_y':
                # Observed hanging campus banner above this entrance, native Go2 RGB.
                s.quad('details','campus_banner',face_y(y+.06,d['center_x']-.68,d['center_x']+.68,3.0,4.42),'campus_banner')
    architecture.exterior(s,layout)


def steelwork(s,layout):
    e=layout['envelope'];c=layout['columns']
    columns = [(x, y) for x in c['x'] for y in c['y'] if [x, y] not in c['omit']]
    columns.append(c['cafe_approach_xy'])
    for x,y in columns:
        h=e['ceiling_z'] if x<e['atrium_x'] else e['atrium_roof_z'];w=c['width'];body=s.body('architecture',f'column_{x}_{y}',[x,y,0])
        s.box('architecture','column_web',[0,0,h/2],[.055,w-.035,h],'white',parent=body)
        for xx in [-w/2+.0175,w/2-.0175]:s.box('architecture','column_flange',[xx,0,h/2],[.035,w,h],'white',parent=body)
        s.box('details','column_footplate',[x,y,.02],[w+.09,w+.09,.04],'metal',collision=False)
        for dx in [-.11,.11]:
            for dy in [-.11,.11]:s.sphere('details','baseplate_bolt',[x+dx,y+dy,.045],.014,'metal')


def walls(s,layout):
    e=layout['envelope'];x0,x1,y0,y1=e['xmin'],e['xmax'],e['ymin'],e['ymax'];h=e['ceiling_z']
    architecture.endwall(s,layout)
    r=layout['reception'];x=r['wall_x'];a,b=r['y'];lo,hi=r['opening_y'];z0,z1=r['opening_z']
    for aa,bb in [(a,lo),(hi,b)]:
        s.box('architecture','reception_pier',[x,(aa+bb)/2,r['height']/2],[.18,bb-aa,r['height']],'osb');finish_x(s,'architecture','reception_osb',x-.092,aa,bb,0,r['height'],'osb',(.9,1.1))
    for za,zb in [(0,z0),(z1,r['height'])]:
        s.box('architecture','reception_spandrel',[x,(lo+hi)/2,(za+zb)/2],[.18,hi-lo,zb-za],'osb');finish_x(s,'architecture','osb_front',x-.092,lo,hi,za,zb,'osb',(.9,1.1))
    s.box('details','reception_worktop',[x-.18,(lo+hi)/2,z0],[.65,hi-lo+.12,.045],'white')
    s.box('details','reception_privacy_apron',[x-.51,hi-1.10,z0+.12],[.035,2.12,.24],'white',collision=False)
    pw,ph,pz=r['plaque_width'],r['plaque_height'],r['plaque_z']
    s.box('details','reception_plaque',[x-.11,(lo+hi)/2,pz],[.028,pw,ph],'black',collision=False)
    finish_x(s,'details','reception_text',x-.128,(lo+hi)/2-pw/2,(lo+hi)/2+pw/2,pz-ph/2,pz+ph/2,'reception_sign',(pw,ph))
    for yy in [lo+.02,hi-.02]:s.box('details','reception_small_detector',[x-.12,yy,2.23],[.035,.035,.065],'white',collision=False,rounding=.008)
    if r['shutter_closed']:
        s.box('architecture','reception_shutter',[x-.012,(lo+hi)/2,(z0+z1)/2],[.025,hi-lo,z1-z0],'metal')
        # A continuous profile avoids aliasing/coplanar artifacts of dozens of
        # thin individual slat boxes while retaining the visible closed shutter.
        finish_x(s,'details','shutter_continuous_finish',x-.03,lo,hi,z0,z1,'shutter_metal',(hi-lo,.256))
    else:
        # Photographic appearance behind separately modelled glazing/frame. No
        # claim that the baked interior is a surveyed 3D room or RGB projection.
        finish_x(s,'details','reception_window_photo',x+.05,lo,hi,z0,z1,'reception_window',(hi-lo,z1-z0))
        s.box('architecture','reception_glazing',[x+.03,(lo+hi)/2,(z0+z1)/2],[.018,hi-lo,z1-z0],'glass')
        for yy in np.linspace(lo,hi,5):s.box('details','reception_window_mullion',[x-.025,yy,(z0+z1)/2],[.06,.035,z1-z0],'metal',collision=False)
        s.box('details','reception_roller_header',[x-.03,(lo+hi)/2,z1],[.09,hi-lo,.14],'metal',collision=False)
    n=layout['noticeboard'];a,b=n['y'];x=n['wall_x'];s.box('architecture','osb_notice_wall',[x,(a+b)/2,n['height']/2],[.18,b-a,n['height']],'osb')
    finish_x(s,'architecture','osb_notice_finish',x-.092,a,b,0,n['height'],'osb',(.9,1.1))
    for z in np.arange(.8,n['height'],.8):s.box('details','osb_panel_joint',[x-.096,(a+b)/2,z],[.003,b-a,.004],'oak',collision=False)
    cy,cz,w,hh=n['board_y'],n['board_z'],n['board_width'],n['board_height']
    # Mobile board is a freestanding object asset positioned against the wall, with full collision.
    nb=s.object_body('noticeboard','mobile_noticeboard',[x-.20,cy,0],0)
    s.box('furniture','cork_notice_board',[.02,0,cz],[.035,w,hh],'cork',collision=True,parent=nb)
    for yy in [-w/2,w/2]:
        s.box('furniture','board_side_frame',[-.005,yy,cz],[.04,.035,hh+.06],'metal',collision=False,parent=nb)
        s.cylinder('furniture','board_leg',[0,yy,.1],[0,yy,cz-hh/2],.016,'metal',parent=nb)
        s.cylinder('furniture','board_foot',[-.22,yy,.06],[.23,yy,.06],.014,'metal',collision=True,parent=nb)
        for xx in [-.22,.23]:s.sphere('furniture','board_castor',[xx,yy,.04],.032,'rubber',parent=nb)
    for zz in [cz-hh/2,cz+hh/2]:s.box('furniture','board_horiz_frame',[-.005,0,zz],[.04,w+.05,.035],'metal',collision=False,parent=nb)
    # Upper OSB and an open corridor recess are visual completions from phone views.
    s.box('architecture','upper_osb_backdrop',[x1+.04,12.5,5.0],[.16,5.4,2.8],'osb',collision=False,group=4)
    fixtures.reception_recess(s,layout)
    # Wood-clad pod front with actual openings; no filling of those doorways.
    pod=layout['wood_pod'];y=pod['wall_y'];cuts=sorted(pod['wc_openings']);edges=[pod['x0'],*[v for cut in cuts for v in cut],pod['x1']]
    for i in range(0,len(edges)-1,2):
        aa,bb=edges[i:i+2];s.box('architecture','wood_pod_wall',[(aa+bb)/2,y,pod['height']/2],[bb-aa,.14,pod['height']],'wc_timber');finish_y(s,'architecture','oak_wall_finish',y-.072,aa,bb,0,pod['height'],'wc_timber',(2.0,1.2))
    for a,b in cuts:
        s.box('architecture','wc_lintel',[(a+b)/2,y,2.57],[b-a,.15,.96],'wc_timber')
        finish_y(s,'details','wc_horizontal_lintel_finish',y-.078,a,b,2.09,3.05,'wc_timber',(2.0,1.2))
        # Recessed, closed leaf preserves the visible doorway and safe collision.
        if not pod.get('open_washrooms'):s.box('architecture','wc_door_leaf',[(a+b)/2,y+.14,1.03],[b-a-.05,.045,2.06],'frame')
    # Opposite side of the same pod is also wood-clad; visible from high-Y lounge.
    y=pod['rear_wall_y'];start=pod['rear_x0'];end=pod['x1'];a,b=cuts[-1]
    # Keep the timber pod above and behind the fridge without bisecting its cabinet.
    recess_end = layout['cafe']['fridge_recess_back_x']
    if start < recess_end:
        lower, upper = 2.24, pod['height']
        s.box('architecture','fridge_recess_header',[(start+recess_end)/2,y,(lower+upper)/2],
              [recess_end-start,.14,upper-lower],'white')
        start = recess_end
    for aa,bb in [(start,a),(b,end)]:
        if bb<=aa:continue
        s.box('architecture','rear_wood_wall',[(aa+bb)/2,y,pod['height']/2],[bb-aa,.14,pod['height']],'wc_timber')
        s.quad('architecture','rear_wood_finish',face_y(y+.072,aa,bb,0,pod['height'])[::-1],'wc_timber',repeat=((bb-aa)/2,pod['height']/1.2))
    s.box('architecture','rear_wc_lintel',[(a+b)/2,y,2.57],[b-a,.15,.96],'wc_timber')
    s.quad('details','rear_wc_horizontal_lintel_finish',face_y(y+.078,a,b,2.09,3.05)[::-1],'wc_timber',repeat=((b-a)/2,.96/1.2))
    if not pod.get('open_washrooms'):s.box('architecture','rear_wc_door',[(a+b)/2,y-.15,1.03],[b-a-.05,.045,2.06],'frame')
    if pod.get('open_washrooms'):architecture.washrooms(s,layout)


def bleachers(s,layout):
    b=layout['bleachers'];x0,x1,y0,y1=b['bounds'];depth=(x1-x0)/b['rows']
    for i in range(b['rows']):
        low=x1-(i+1)*depth;high=x1-i*depth;h=(i+1)*b['rise']
        s.box('bleachers','oak_tier',[(low+high)/2,(y0+y1)/2,h/2],[depth,y1-y0,h],'oak')
        s.quad('bleachers','tier_grain',[[low,y0,h+.001],[high,y0,h+.001],[high,y1,h+.001],[low,y1,h+.001]],'oak',repeat=(depth/1.2,(y1-y0)/1.2))
        finish_x(s,'bleachers','tier_riser',high+.001,y0,y1,h-b['rise'],h,'oak',(.9,.5))
        for yy in np.arange(y0,y1,.9):s.box('details','board_end_joint',[(low+high)/2,yy,h+.002],[depth,.003,.002],'oak',collision=False)
        # Two inset aisles have half-rise walking steps and LED dots.
        for yy in [y0+.23,y1-.23]:
            s.box('bleachers','aisle_half_step',[high-depth*.25,yy,h-b['rise']*.25],[depth*.5,.42,b['rise']*.5],'oak')
            for xx,zz in [(high,h-b['rise']*.5),(high-depth*.5,h)]:s.cylinder('details','stair_led',[xx+.004,yy,zz-.08],[xx+.008,yy,zz-.08],.024,'lamp',collision=False)
    # Continuous sloped parapets, completed from mobile M032, rather than boxes.
    for yy in [y0,y1]:
        vertices=[[x1,yy-.045,0],[x0,yy-.045,0],[x0,yy-.045,b['back_height']],[x1,yy-.045,b['side_parapet']],
                  [x1,yy+.045,0],[x0,yy+.045,0],[x0,yy+.045,b['back_height']],[x1,yy+.045,b['side_parapet']]]
        faces=[(0,1,2),(0,2,3),(4,6,5),(4,7,6),(0,4,5),(0,5,1),(1,5,6),(1,6,2),(2,6,7),(2,7,3),(3,7,4),(3,4,0)]
        uv=[[0,0],[3,0],[3,2],[0,.5]]*2;mesh=s.mesh('bleacher_side_'+str(yy).replace('.','_'),lambda path,v=vertices:write_obj(path,v,faces,uv))
        ET.SubElement(s.world('bleachers'),'geom',name=s._name('bleacher_side'),type='mesh',mesh=mesh,material='hm_oak',group='1',contype='0',conaffinity='0')
        ET.SubElement(s.world('collision'),'geom',name=s._name('bleacher_parapet_collision'),type='mesh',mesh=mesh,**s.collision_attrs())
        s.cylinder('details','orange_handrail',[x1-.10,yy,.70],[x0+.10,yy,b['back_height']-.05],.024,'orange',collision=False)
    s.box('bleachers','bleacher_back',[x0-.035,(y0+y1)/2,b['back_height']/2],[.10,y1-y0,b['back_height']],'oak')
    for i in range(1,b['rows']):
        h=i*b['rise'];xx=x1-i*depth+.008
        for yy in np.linspace(y0+.8,y1-.8,3):s.box('details','charging_socket',[xx,yy,h-.12],[.012,.075,.065],'black',collision=False)


def furnishings(s,layout):
    chairmesh=s.mesh('moulded_chair_shell',chair_shell)
    def chair(name,x,y,yaw):
        parent=s.object_body('chair',name,[x,y,0],yaw)
        ET.SubElement(parent,'geom',name='hm_'+name+'_shell',type='mesh',mesh=chairmesh,material='hm_chair',contype='0',conaffinity='0',group='1')
        collider=s.collision_parent(parent,'furniture')
        ET.SubElement(collider,'geom',name='hm_'+name+'_seat_col',type='box',pos='0 0 .445',size='.22 .215 .0125',**s.collision_attrs())
        ET.SubElement(collider,'geom',name='hm_'+name+'_back_col',type='box',pos='-.27 0 .66',size='.016 .215 .18',**s.collision_attrs())
        for xx in [-.15,.15]:
            for yy in [-.15,.15]:
                bottom=[xx*1.4,yy*1.4,.025];top=[xx,yy,.43];s.cylinder('furniture','chair_leg',bottom,top,.022,'oak',parent=parent)
                s.sphere('furniture','chair_glide',bottom,.024,'rubber',parent=parent)
    def upholstered(item,armchair=False):
        w=.88 if armchair else item['width']
        height_scale=1.0 if armchair else .90
        atype='armchair' if armchair else f"sofa_{round(w*100)}"
        parent=s.object_body(atype,item['id'],[*item['xy'],0],math.radians(item['yaw_deg']))
        shell=s.mesh('tub_'+str(w).replace('.','_'),lambda p:tub_lounge(p,w,height_scale=height_scale))
        piping=s.mesh('tub_piping_'+str(w).replace('.','_'),lambda p:tub_lounge(p,w,True,height_scale=height_scale))
        for name,mesh,mat in [('tub_upholstery',shell,'leather'),('leather_piping',piping,'piping')]:
            ET.SubElement(parent,'geom',name=s._name(name),type='mesh',mesh=mesh,material='hm_'+mat,group='1',contype='0',conaffinity='0')
        s.box('furniture','upholstered_lower_body',[0,-.065,.205*height_scale],[w-.12,.66,.30*height_scale],'leather',parent=parent,rounding=.09)
        s.box('furniture','continuous_seat',[0,.045,.27*height_scale],[w-.34,.60,.36*height_scale],'seat_leather',parent=parent,rounding=.06)
        for xx in ([-w/6,w/6] if not armchair else [0]):
            seam=[[-.45,.08],[-.50,.24],[-.50,.59],[-.465,.72]]
            for (yy,zz),(yyy,zzz) in zip(seam[:-1],seam[1:]):s.cylinder('furniture','rear_upholstery_seam',[xx,yy,zz*height_scale],[xx,yyy,zzz*height_scale],.0018,'piping',parent=parent,collision=False)
        for xx in [-w/2+.18,w/2-.18]:
            for yy in [-.20,.20]:s.cylinder('furniture','small_lounge_foot',[xx,yy,.01],[xx,yy,.06],.018,'rubber',parent=parent,collision=False)
        collider=s.collision_parent(parent,'furniture')
        for name,pos,sz in [('back',[0,-.365,.49],[w/2-.06,.115,.255]),('left',[-w/2+.11,.01,.40],[.085,.35,.30]),('right',[w/2-.11,.01,.40],[.085,.35,.30])]:
            pos[2]*=height_scale
            sz[2]*=height_scale
            ET.SubElement(collider,'geom',name='hm_'+item['id']+'_'+name+'_col',type='box',pos=vec(pos),size=vec(sz),**s.collision_attrs())
    for item in layout['sofas']:upholstered(item)
    for item in layout['armchairs']:upholstered(item,True)
    for item in layout['tables']:
        x,y=item['xy'];yaw=math.radians(item['yaw_deg'])
        atype='round_table' if item['kind']=='round' else 'rect_table'
        parent=s.object_body(atype,item['id'],[x,y,0],yaw)
        if item['kind']=='round':
            r=item['radius'];s.cylinder('furniture','round_table_top',[0,0,.72],[0,0,.755],r,'table_oak',parent=parent)
            s.cylinder('furniture','table_metal_pedestal',[0,0,.025],[0,0,.73],.045,'metal',parent=parent)
            s.cylinder('furniture','table_round_base',[0,0,.008],[0,0,.035],.28,'metal',parent=parent)
            offsets=[(.93,0,math.pi),(-.93,0,0),(0,.93,-math.pi/2),(0,-.93,math.pi/2)]
        else:
            w,d=item['size'];s.box('furniture','cafe_table_top',[0,0,.74],[w,d,.045],item.get('material','table_oak'),parent=parent,rounding=.018)
            for xx in [-w/2+.12,w/2-.12]:
                for yy in [-d/2+.1,d/2-.1]:s.cylinder('furniture','table_timber_leg',[xx,yy,.02],[xx*.94,yy*.94,.72],.035,'oak',parent=parent)
            offsets=[(xx,side*(d/2+.35),-side*math.pi/2) for xx in np.linspace(-w*.32,w*.32,3) for side in [-1,1]]
        for i,(dx,dy,a) in enumerate(offsets):
            c,ss=math.cos(yaw),math.sin(yaw);chair(item['id']+f'_chair{i}',x+c*dx-ss*dy,y+ss*dx+c*dy,yaw+a)


def cafe(s,layout):
    architecture.cafe(s,layout)


def details(s,layout):
    e=layout['envelope'];architecture.vending(s,layout)
    for group in layout['bins']:
        for i,color in enumerate(group['colors']):
            xx,yy=group['xy'];xx+=i*.30 if group['axis']=='x' else 0;yy+=i*.30 if group['axis']=='y' else 0
            bin_body=s.object_body(f'recycling_bin_{color}',f"{group['id']}_{i}_{color}",[xx,yy,0],0)
            s.cylinder('furniture','recycling_bin',[0,0,.025],[0,0,.63],.135,'metal',parent=bin_body)
            s.cylinder('furniture','bin_liner_rim',[0,0,.61],[0,0,.635],.138,'black',collision=False,parent=bin_body)
            s.cylinder('furniture','recycling_lid',[0,0,.635],[0,0,.755],.147,color,parent=bin_body)
            s.cylinder('furniture','bin_hole',[0,0,.7555],[0,0,.757],.101,'black',collision=False,parent=bin_body)
            s.cylinder('furniture','bin_base_ring',[0,0,.025],[0,0,.038],.136,'metal',collision=False,parent=bin_body)
    # Two reference screens: artwork, frame and mounting are separate.
    for x,y,yaw in [(e['xmin']+.105,float(np.mean(layout['vending']['y'])),math.pi/2)]:
        parent=s.body('details','information_screen_'+str(y),[x,y,2.95],yaw)
        s.box('details','screen_frame',[0,0,0],[1.65,.07,.96],'frame',collision=False,parent=parent,rounding=.015)
        s.quad('details','screen_content',[[-.79,-.039,-.43],[.79,-.039,-.43],[.79,-.039,.43],[-.79,-.039,.43]],'screen',parent=parent)
    fixtures.parking_fire_equipment(s,layout)
    # N002: the AED is on the narrow right pier, not across the shutter.
    s.box('details','aed_box',[21.60,-.15,1.10],[.22,.28,.33],'green',rounding=.06)
    finish_x(s,'details','aed_label',21.48,-.27,-.03,.98,1.22,'aed',(.24,.24))
    fixtures.bin_station(s,layout)


def roof_and_lights(s,layout):
    architecture.roof(s,layout)


def robot(layout):
    source=SHARE/'scenes/go2'
    original=ET.parse(source/'go2.xml').getroot();root=ET.Element('mujocoinclude')
    for section in original:
        if section.tag in ['compiler','option']:continue
        child=copy.deepcopy(section)
        if child.tag=='asset':
            for mesh in child.findall('mesh'):mesh.set('file','../../../receptionist_mujoco/src/rcpt_mujoco/scenes/go2/assets/'+mesh.get('file'))
        if child.tag=='worldbody':
            base=child.find("body[@name='base_link']");r=layout['robot'];x,y,yaw=r['spawn'];base.set('pos',vec([x,y,.32]));base.set('quat',vec([math.cos(yaw/2),0,0,math.sin(yaw/2)]))
            ET.SubElement(base,'camera',name='go2_front',pos=vec(r['camera_position_in_body']),xyaxes='0 -1 0 0 0 1',fovy=str(r['camera_fovy_deg']))
            # Sensor ID/order and the original IMU/L1 sites are left intact.
        if child.tag=='keyframe':
            cfg=yaml.safe_load((SHARE/'config/go2.yaml').read_text());joint_order=[j.get('name') for j in original.find('worldbody').iter('joint')]
            values=dict(zip(cfg['joint_names'],cfg['default_angles']));q=[x,y,.32,math.cos(yaw/2),0,0,math.sin(yaw/2),*[values[j] for j in joint_order]]
            for key in child:key.set('qpos',vec(q));key.set('ctrl',' '.join('0' for _ in range(12)))
        root.append(child)
    write_xml(ROOT/'scene/robot.xml',root)
    policy=SHARE/'policies/go2/walk.pt';shutil.copy2(SHARE/'config/go2.yaml',ROOT/'config/go2.yaml')
    # The controller implementation is imported from this repository, never forked.
    return dict(source=str(source.relative_to(REPO)/'go2.xml'),policy=str(policy.relative_to(REPO)),mesh_license=str((source/'LICENSE.unitree_mujoco').relative_to(REPO)),policy_licenses=[str((SHARE/'policies/go2'/name).relative_to(REPO)) for name in ['LICENSE','LICENSE.adapter']],source_sha256=hashlib.sha256((source/'go2.xml').read_bytes()).hexdigest(),
        policy_sha256=hashlib.sha256(policy.read_bytes()).hexdigest(),meshes=[dict(file=str(p.relative_to(REPO)),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sorted((source/'assets').glob('*.obj'))],changes=['spawn pose and default standing state','additional approximate front camera'],
        preserved=['inertials','joint limits','actuator definitions','IMU sensors','L1 site','motor control policy and named joint configuration'])


def cameras(s,layout):
    views=[('hall_overview',[26,-9,18],[8,7,1.6],52),('hall_front',[18,10,1.60],[17,-1,2.2],70),
           ('hall_lounge',[13.5,12,1.6],[5.8,13.5,1.2],68),('hall_bleachers',[16,7,1.6],[8,5.5,1.5],70),
           ('hall_reception',[17,7.5,1.6],[21.8,3.6,1.5],62),('hall_cafe',[-1.5,8,1.6],[3.65,7.7,1.5],68),
           ('hall_glazing',[8.0,10.6,1.6],[11,15.4,2.5],70),('hall_ceiling',[9,9,1.6],[6,6,5],90),
           ('hall_noticeboard',[18.75,14.55,1.62],[21.5,13.3,1.35],58)]
    views.extend((view['name'], view['eye'], view['target'], view['fovy']) for view in layout['reference_views'])
    world=s.world('cameras');records=[]
    for name,eye,target,fovy in views:
        z=np.array(eye)-target;z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x)
        ET.SubElement(world,'camera',name=name,pos=vec(eye),xyaxes=vec([*x,*y]),fovy=str(fovy));records.append(dict(name=name,eye=eye,target=target,fovy=fovy,calibrated=False))
    (ROOT/'config/views.json').write_text(json.dumps(records,indent=2))


def prune_assets():
    root=ET.parse(ROOT/'scene/materials.xml').getroot();asset=root.find('asset')
    used=set()
    for path in (ROOT/'scene').glob('*.xml'):
        if path.name=='materials.xml':continue
        used.update(e.get('material') for e in ET.parse(path).getroot().iter() if e.get('material'))
    for e in list(asset):
        if e.tag=='material' and e.get('name') not in used:asset.remove(e)
    textures_used={e.get('texture') for e in asset.findall('material') if e.get('texture')}
    for e in list(asset):
        if e.tag=='texture' and e.get('type')!='skybox' and e.get('name') not in textures_used:asset.remove(e)
    write_xml(ROOT/'scene/materials.xml',root)
    texture_files={e.get('file') for e in asset.findall('texture') if e.get('file')}
    meshes=ET.parse(ROOT/'scene/meshes.xml').getroot();canonical={}
    for element in meshes.iter('mesh'):
        filename=element.get('file');digest=hashlib.sha256((ROOT/'assets'/filename).read_bytes()).hexdigest()
        if digest in canonical:element.set('file',canonical[digest])
        else:canonical[digest]=filename
    write_xml(ROOT/'scene/meshes.xml',meshes)
    mesh_files={e.get('file') for e in meshes.iter('mesh')}
    for directory,keep in [(ROOT/'assets/textures',texture_files),(ROOT/'assets/meshes',{Path(f).name for f in mesh_files})]:
        for path in directory.iterdir():
            if path.is_file() and path.name not in keep:path.unlink()
    records=json.loads((ROOT/'config/textures.json').read_text())
    (ROOT/'config/textures.json').write_text(json.dumps([e for e in records if Path(e['file']).name in texture_files],indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.parse_args()
    layout=yaml.safe_load((ROOT/'config/layout.yaml').read_text())
    material_assets();s=Scene();floor(s,layout);glazing(s,layout);steelwork(s,layout);walls(s,layout);bleachers(s,layout);furnishings(s,layout);cafe(s,layout);details(s,layout);roof_and_lights(s,layout);cameras(s,layout);s.finish();rp=robot(layout)
    for with_robot,name in [(True,'hall_go2.xml'),(False,'hall.xml')]:
        root=ET.Element('mujoco',model='hall_mu_go2' if with_robot else 'hall_mu')
        ET.SubElement(root,'compiler',angle='radian',meshdir='../assets',texturedir='../assets/textures',autolimits='true')
        ET.SubElement(root,'option',timestep='.002',gravity='0 0 -9.81',cone='elliptic',impratio='100')
        visual=ET.SubElement(root,'visual');ET.SubElement(visual,'global',offwidth='1920',offheight='1080',azimuth='115',elevation='-35')
        ET.SubElement(visual,'quality',shadowsize='2048',offsamples='4');ET.SubElement(visual,'headlight',ambient='.40 .41 .42',diffuse='.24 .24 .24',specular='.1 .1 .1')
        ET.SubElement(visual,'map',znear='.01',zfar='200',shadowscale='.6')
        ET.SubElement(root,'statistic',center='9 7 1',extent='18')
        for file in ['materials','meshes',*s.modules]:ET.SubElement(root,'include',file=file+'.xml')
        if with_robot:ET.SubElement(root,'include',file='robot.xml')
        write_xml(ROOT/'scene'/name,root)
    prune_assets()
    manifest=dict(schema=1,name='hall_mu',units='metres',up_axis='Z',layout_sha256=hashlib.sha256((ROOT/'config/layout.yaml').read_bytes()).hexdigest(),robot=rp,
        geometric_reference='data/go2/survey.json',visual_reference='config/textures.json',modules=list(s.modules),visual_primitive_records=len(s.manifest),procedural_mesh_assets=len(s.meshes),
        photorealism_note='Native MuJoCo raster renderer, real photographic patches plus procedural surfaces; no calibrated RGB-LiDAR projection or physically validated photometry.',
        exclusions=['people','transient promotional boards','reflections as objects','unverified exterior lidar returns'],
        uncertainty='Measured/inferred/visually estimated evidence is specified in config/layout.yaml. No new ground truth claimed.')
    (ROOT/'scene/model.json').write_text(json.dumps(manifest,indent=2))
    import mujoco
    m=mujoco.MjModel.from_xml_path(str(ROOT/'scene/hall_go2.xml'))
    print(json.dumps(dict(scene=str(ROOT/'scene/hall_go2.xml'),geoms=m.ngeom,meshes=m.nmesh,textures=m.ntex,bodies=m.nbody,qpos=m.nq,sensors=m.nsensor,actuators=m.nu),indent=2))


if __name__=='__main__':main()
