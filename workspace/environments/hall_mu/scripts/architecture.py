"""Hall_mu2 visual corrections; dimensions remain explicit visual estimates.

Retains the fitted hall/odom coordinate system. No sensor registration or SLAM.
All exterior objects are noncolliding context, never additional measured points.
"""
import math
import xml.etree.ElementTree as ET
import numpy as np
from geometry import ROOT,vec,write_obj
import json


def panel_x(s,module,name,x,a,b,z0,z1,material,positive=False):
    ys=[a,b] if positive else [b,a]
    s.quad(module,name,[[x,ys[0],z0],[x,ys[1],z0],[x,ys[1],z1],[x,ys[0],z1]],material)


def panel_y(s,module,name,y,a,b,z0,z1,material,group=1):
    xs=[b,a] if group==5 and y<0 else [a,b]
    s.quad(module,name,[[xs[0],y,z0],[xs[1],y,z0],[xs[1],y,z1],[xs[0],y,z1]],material,group=group)


def mesh_lattice(path,width=1.2,height=1.02):
    verts=[];faces=[]
    # Expanded-metal appearance with real open diamonds (no alpha texture).
    for sign in [-1,1]:
        slope=sign*.65
        for intercept in np.arange(-width,height+width,.04):
            hits=[]
            for y in [0,width]:
                z=slope*y+intercept
                if 0<=z<=height:hits.append([y,z])
            for z in [0,height]:
                y=(z-intercept)/slope
                if 0<y<width:hits.append([y,z])
            if len(hits)!=2:continue
            a,b=np.array(hits);delta=b-a
            if np.linalg.norm(delta)<.01:continue
            n=np.array([-delta[1],delta[0]])/np.linalg.norm(delta)*.0018;start=len(verts)
            for x in [-.003,.003]:
                for p in [a+n,b+n,b-n,a-n]:verts.append([x,*p])
            for f in [(0,1,2),(0,2,3),(4,6,5),(4,7,6),(0,4,5),(0,5,1),(1,5,6),(1,6,2),(2,6,7),(2,7,3),(3,7,4),(3,4,0)]:faces.append(tuple(start+k for k in f))
    write_obj(path,verts,faces)


def beam(s,name,center,length,axis,depth=.34,width=.17):
    # Visual I section; overhead only, no inaccessible collision geometry.
    dimensions=[length,width,depth] if axis=='x' else [width,length,depth]
    web=dimensions.copy();web[1 if axis=='x' else 0]=.025
    s.box('roof',name+'_web',center,web,'steel_paint',collision=False,group=4)
    for dz in [-depth/2+.0125,depth/2-.0125]:
        d=dimensions.copy();d[2]=.025;s.box('roof',name+'_flange',[center[0],center[1],center[2]+dz],d,'steel_paint',collision=False,group=4)


def roof(s,layout):
    e=layout['envelope'];r=layout['roof'];x0,x1,y0,y1=e['xmin'],e['xmax'],e['ymin'],e['ymax'];z=e['ceiling_z'];edge=e['atrium_x']
    s.box('roof','rough_ceiling',[(x0+edge)/2,(y0+y1)/2,z+.06],[edge-x0,y1-y0,.12],'ceiling_panel',collision=False,group=4)
    for x in np.arange(x0,edge+.01,r['joist_pitch']):beam(s,'ceiling_joist',[x,(y0+y1)/2,z-.14],y1-y0,'y',.22,.11)
    for yy in [y0+.10,3.55,9.9,y1-.10]:beam(s,'main_girder',[(x0+edge)/2,yy,z-.25],edge-x0,'x',.40,.20)
    # Board joints/fasteners are observed; grid pitch is estimated.
    for yy in np.arange(y0+1.2,y1,r.get('panel_joint_pitch',1.2)):s.box('roof','acoustic_panel_joint',[(x0+edge)/2,yy,z-.002],[edge-x0,.003,.004],'ceiling_seam',collision=False,group=4)
    for yy in r['duct_y']:
        zz=r['duct_z'];end=r['duct_end_x'];radius=r['duct_radius'];start=x0+(.8 if yy>5 else .2)
        s.cylinder('roof','corridor_spiral_duct',[start,yy,zz],[end,yy,zz],radius,'duct',collision=False,group=4)
        for xx in np.arange(start+.2,end,.22):s.cylinder('roof','spiral_seam',[xx,yy,zz],[xx+.009,yy,zz],radius+.003,'metal',collision=False,group=4)
        s.cylinder('roof','duct_end_cap',[end,yy,zz],[end+.015,yy,zz],radius,'duct_cap',collision=False,group=4)
        for xx in np.arange(x0+1,end,2.4):
            s.cylinder('roof','duct_hanger',[xx,yy,z-.03],[xx,yy,zz+radius],.005,'metal',collision=False,group=4)
            inward=1 if yy<5 else -1
            s.cylinder('roof','duct_jet_ring',[xx,yy+inward*(radius-.01),zz],[xx,yy+inward*(radius+.018),zz],.072,'metal',collision=False,group=4)
            s.cylinder('roof','duct_jet_dark',[xx,yy+inward*(radius+.019),zz],[xx,yy+inward*(radius+.021),zz],.055,'black',collision=False,group=4)
        # Observed elbow into the service/cafe sector, not a third central duct.
        if yy<5:
            cx,cy=2.7,yy+.65
            for a,b in zip(np.linspace(-math.pi/2,0,13)[:-1],np.linspace(-math.pi/2,0,13)[1:]):
                s.cylinder('roof','duct_elbow',[cx+.65*math.cos(a),cy+.65*math.sin(a),zz],[cx+.65*math.cos(b),cy+.65*math.sin(b),zz],radius,'duct',collision=False,group=4)
            s.cylinder('roof','cafe_branch',[cx+.65,cy,zz],[cx+.65,4.1,zz],radius,'duct',collision=False,group=4)
    for yy in [.20,2.9,11.0,14.55]:
        s.cylinder('roof','red_longitudinal_pipe',[x0,yy,z-.31],[edge,yy,z-.31],.026,'pipe_red',collision=False,group=4)
        for xx in np.arange(x0+.4,edge,2.3):
            s.cylinder('roof','pipe_support',[xx,yy,z-.04],[xx,yy,z-.31],.004,'metal',collision=False,group=4)
            s.cylinder('roof','pipe_coupling',[xx-.025,yy,z-.31],[xx+.025,yy,z-.31],.032,'pipe_red',collision=False,group=4)
    for xx in [-3.6,3.5,10.5,14.35,21.8]:
        s.cylinder('roof','red_cross_feed',[xx,y0+.2,z-.34],[xx,y1-.2,z-.34],.032,'pipe_red',collision=False,group=4)
    for yy in r['linear_tracks_y']:
        h=r['light_z'];s.box('roof','continuous_light_rail',[(x0+edge)/2,yy,h],[edge-x0,.055,.065],'metal',collision=False,group=4)
        for xx in np.arange(x0+.4,edge-1.0,2.5):
            length=min(2.35,edge-xx-.05)
            s.box('roof','linear_led_segment',[xx+length/2,yy,h-.035],[length,.037,.018],'lamp',collision=False,group=4)
            for dx in [0,length]:s.cylinder('roof','light_wire',[xx+dx,yy,h],[xx+dx,yy,z-.05],.0025,'metal',collision=False,group=4)
    # N032 shows the end-wall elbow into the service-sector ceiling, not a
    # third longitudinal duct. Only the visible elbow/short branch is completed.
    cx,cy=x0+.8,r['duct_y'][1]-.6;zz=r['duct_z'];rad=r['duct_radius']
    for a,b in zip(np.linspace(math.pi/2,math.pi,15)[:-1],np.linspace(math.pi/2,math.pi,15)[1:]):
        s.cylinder('roof','observed_endwall_elbow',[cx+.6*math.cos(a),cy+.6*math.sin(a),zz],[cx+.6*math.cos(b),cy+.6*math.sin(b),zz],rad,'duct',collision=False,group=4)
    s.cylinder('roof','visible_endwall_branch',[cx-.6,cy,zz],[cx-.6,10.8,zz],rad,'duct',collision=False,group=4)
    # Thin dark cable trays visible beside the structural girders (N005/N045).
    for yy in [3.36,10.12]:
        s.box('roof','observed_cable_tray',[(x0+edge)/2,yy,z-.20],[edge-x0,.16,.045],'frame',collision=False,group=4)
    for xx in [7.6,10.7,13.4]:
        s.box('roof','grada_cross_rail',[xx,6.7,4.13],[.045,6.2,.05],'metal',collision=False,group=4)
        for yy in [4.8,7.7]:s.box('roof','grada_cross_led',[xx,yy,4.10],[.035,2.4,.015],'lamp',collision=False,group=4)
    for yy in [2.4,12.25]:
        for xx in [-1,4.8,10.6]:
            s.cylinder('roof','speaker_wire',[xx,yy,z],[xx,yy,3.85],.0025,'black',collision=False,group=4)
            s.sphere('roof','suspended_white_sphere',[xx,yy,3.77],.10,'white',group=4)
    # Two upper levels and perforated metal railings, observed N001/N055.
    # These are across X edges of the void, not along its glazed Y facades.
    rail=s.mesh('expanded_gallery_metal',mesh_lattice)
    for level in r['gallery_levels']:
        for xx,direction in [(edge,-1),(x1,1)]:
            s.box('roof','gallery_floor',[xx+direction*.60,(y0+y1)/2,level],[1.2,y1-y0,.18],'concrete',collision=False,group=4)
            beam(s,'atrium_edge_girder',[xx,(y0+y1)/2,level-.24],y1-y0,'y',.48,.23)
            for yy in np.arange(y0+.05,y1-1.1,1.2):
                ET.SubElement(s.world('roof'),'geom',name=s._name('perforated_gallery_panel'),type='mesh',mesh=rail,pos=vec([xx,yy,level+.12]),material='hm_rail_mesh',group='4',contype='0',conaffinity='0')
                s.box('roof','gallery_upright',[xx,yy,level+.64],[.035,.035,1.14],'metal',collision=False,group=4)
            s.box('roof','gallery_wood_handrail',[xx,(y0+y1)/2,level+1.22],[.075,y1-y0,.07],'oak',collision=False,group=4)
            s.box('roof','gallery_toe_rail',[xx,(y0+y1)/2,level+.12],[.04,y1-y0,.035],'metal',collision=False,group=4)
        for yy in [y0,y1]:beam(s,'atrium_glass_crossbeam',[(edge+x1)/2,yy,level-.12],x1-edge,'x',.33,.18)
    high=e['atrium_roof_z']
    s.box('roof','covered_reception_strip',[x1+1.25,(y0+y1)/2,z+.06],[2.5,y1-y0,.12],'ceiling_panel',collision=False,group=4)
    # N002/N005 show a covered low reception bay, not an exposed gallery
    # directly above the shutter. Its forward reach is visually inferred.
    cover_x=r['reception_overhang_x'];ya,yb=r['reception_overhang_y']
    s.box('roof','reception_low_bay_ceiling',[(cover_x+x1+2.5)/2,(ya+yb)/2,z+.06],[x1+2.5-cover_x,yb-ya,.12],'ceiling_panel',collision=False,group=4)
    for xx in np.arange(cover_x+.3,x1+2.5,1.8):beam(s,'reception_bay_joist',[xx,(ya+yb)/2,z-.14],yb-ya,'y',.22,.11)
    for yy in [ya+.18,yb-.18]:
        s.cylinder('roof','reception_red_pipe',[cover_x,yy,z-.32],[x1+2.5,yy,z-.32],.026,'pipe_red',collision=False,group=4)
        s.box('roof','reception_linear_lamp',[(cover_x+x1)/2,yy,4.18],[x1-cover_x,.04,.05],'lamp',collision=False,group=4)
    # L-shaped low cover seen over the public reception recess in N005.
    # It leaves the main atrium open; forward depth remains visually estimated.
    rx=r.get('recess_forward_cover_x',18.5);ra,rb=layout['reception_recess']['y']
    s.box('roof','recess_forward_rough_ceiling',[(rx+x1+2.5)/2,(ra+rb)/2,z+.06],[x1+2.5-rx,rb-ra,.12],'ceiling_panel',collision=False,group=4)
    for xx in np.arange(rx+.2,x1+2.5,1.8):beam(s,'recess_forward_joist',[xx,(ra+rb)/2,z-.14],rb-ra,'y',.22,.11)
    for yy in [ra+.10,rb-.12]:
        beam(s,'recess_forward_girder',[(rx+x1+2.5)/2,yy,z-.25],x1+2.5-rx,'x',.40,.20)
        s.box('roof','recess_forward_cable_tray',[(rx+x1+2.5)/2,yy+.12,z-.20],[x1+2.5-rx,.12,.045],'frame',collision=False,group=4)
    for xx in [rx+.4,rx+2.8,rx+5.0]:
        s.cylinder('roof','recess_cross_red_pipe',[xx,ra+.15,z-.36],[xx,rb-.15,z-.36],.025,'pipe_red',collision=False,group=4)
        for yy in [ra+.4,rb-.4]:s.cylinder('roof','recess_pipe_hanger',[xx,yy,z],[xx,yy,z-.36],.004,'metal',collision=False,group=4)
    # A neutral visual closure behind the observed interior avoids falsely
    # showing exterior sky through the unmodelled rooms beyond the OSB blocks.
    # Leave the evidenced public/stair recess open below its soffit.
    ra,rb=layout.get('reception_recess',{}).get('y',[3.55,9.95]);rh=layout.get('reception_recess',{}).get('height',3.15)
    for aa,bb in [(y0,ra),(rb,y1)]:s.box('roof','neutral_unmeasured_interior_backdrop',[x1+2.6,(aa+bb)/2,high/2],[.12,bb-aa,high],'plaster',collision=False,group=4)
    s.box('roof','neutral_recess_upper_backdrop',[x1+2.6,(ra+rb)/2,(rh+high)/2],[.12,rb-ra,high-rh],'plaster',collision=False,group=4)
    for level in r['gallery_levels']:s.box('roof','interior_gallery_slab',[x1+1.3,(y0+y1)/2,level],[2.6,y1-y0,.15],'concrete',collision=False,group=4)
    for xx in [x1+.05,x1+1.85]:beam(s,'reception_joist',[xx,(y0+y1)/2,z-.15],y1-y0,'y',.22,.11)
    s.box('roof','neutral_upper_atrium_cap',[(edge+x1)/2,(y0+y1)/2,high],[x1-edge,y1-y0,.12],'ceiling_panel',collision=False,group=4)
    for yy in [2.2,7.3,12.4]:
        xx=18.0;h=6.2;s.cylinder('roof','ring_suspension',[xx,yy,high],[xx,yy,h],.003,'metal',collision=False,group=4)
        for a,b in zip(np.linspace(0,math.tau,49)[:-1],np.linspace(0,math.tau,49)[1:]):
            s.cylinder('roof','thin_pendant_ring',[xx+.73*math.cos(a),yy+.73*math.sin(a),h],[xx+.73*math.cos(b),yy+.73*math.sin(b),h],.019,'frame',collision=False,group=4)
    world=s.world('lighting')
    ET.SubElement(world,'light',name='hm_sun',pos='-10 26 18',dir='.35 -.8 -1',directional='true',castshadow='true',ambient='.10 .10 .10',diffuse='.48 .44 .35',specular='.28 .27 .23')
    # Seven scene lights plus the headlight fit the native OpenGL light budget.
    for i,(x,y,zz) in enumerate([(0,12,4),(9,2,4),(9,12,4),(18,4,8),(18,12,8)]):
        ET.SubElement(world,'light',name=f'hm_fill_{i}',pos=vec([x,y,zz]),dir='0 0 -1',ambient='.045 .045 .045',diffuse='.30 .30 .29',specular='.035 .035 .035',castshadow='false',attenuation='1 .012 .001')
    ET.SubElement(world,'light',name='hm_bar_fill',pos='.8 7.3 2.95',dir='.7 0 -.7',ambient='.025 .024 .022',diffuse='.38 .35 .30',specular='.06 .06 .05',castshadow='false',attenuation='1 .02 .001')


def endwall(s,layout):
    e=layout['envelope'];x=e['xmin'];a,b=layout['cafe']['kitchen_opening_y'];h=e['ceiling_z']
    for lo,hi in [(e['ymin'],a),(b,e['ymax'])]:s.box('architecture','end_wall_pier',[x,(lo+hi)/2,h/2],[.16,hi-lo,h],'plaster')
    for lo,hi in [(0,1.02),(2.32,h)]:s.box('architecture','kitchen_window_spandrel',[x,(a+b)/2,(lo+hi)/2],[.16,b-a,hi-lo],'plaster')
    s.box('architecture','kitchen_window_glass',[x-.02,(a+b)/2,1.67],[.015,b-a,1.30],'glass')
    for yy in [a,b]:s.box('details','kitchen_window_jamb',[x+.09,yy,1.67],[.035,.035,1.34],'metal',collision=False)
    for zz in [1.02,2.32]:s.box('details','kitchen_window_rail',[x+.09,(a+b)/2,zz],[.035,b-a,.035],'metal',collision=False)
    for yy in np.arange(a+1.3,b,1.3):s.box('details','kitchen_glass_join',[x+.10,yy,1.67],[.015,.009,1.28],'metal',collision=False)
    # Closed staff/emergency doors are observed next to the window/end wall.
    for yy,w in [(1.1,1.8),(4.1,.75)]:
        s.box('details','white_staff_door',[x+.09,yy,1.1],[.045,w,2.2],'white',collision=False)
        for y in [yy-w/2,yy+w/2]:s.box('details','staff_door_trim',[x+.12,y,1.12],[.025,.028,2.25],'metal',collision=False)
        s.cylinder('details','door_panic_bar',[x+.145,yy-w*.35,1.05],[x+.145,yy+w*.35,1.05],.013,'metal',collision=False)
    # Only the visible shallow kitchen is completed behind this real opening.
    s.box('furniture','kitchen_back_wall',[x-1.8,(a+b)/2,1.55],[.12,b-a,3.1],'kitchen_tile',collision=False)
    # Neutral enclosure of this shallow visual backdrop: no outdoor sky through
    # the window margins, without claiming the hidden kitchen floor plan.
    for yy in [a-.04,b+.04]:
        s.box('furniture','kitchen_backdrop_side',[x-.90,yy,1.55],[1.92,.08,3.1],'kitchen_tile',collision=False)
    for zz in [-.04,3.10]:
        s.box('furniture','kitchen_backdrop_cap',[x-.90,(a+b)/2,zz],[1.92,b-a+.16,.08],'plaster',collision=False)
    s.box('furniture','kitchen_workbench',[x-1.24,(a+b)/2,.91],[.75,b-a-.2,.065],'metal',collision=False)
    ha,hb=layout['cafe']['kitchen_hood_y']
    s.box('furniture','kitchen_hood',[x-.95,(ha+hb)/2,2.23],[1.2,hb-ha,.34],'metal',collision=False,rounding=.02)
    for yy in np.arange(ha+.12,hb-.1,.15):s.box('details','hood_filter',[x-.32,yy,2.07],[.02,.08,.10],'black',collision=False)
    for yy in layout['cafe']['kitchen_sink_y']:
        s.box('details','kitchen_sink',[x-1.1,yy,.951],[.42,.55,.014],'black',collision=False,rounding=.035)
        s.cylinder('details','kitchen_faucet',[x-1.47,yy,.96],[x-1.47,yy,1.24],.012,'metal',collision=False)
        s.cylinder('details','kitchen_spout',[x-1.47,yy,1.24],[x-1.10,yy,1.24],.012,'metal',collision=False)
    for yy in np.arange(a+.4,a+1.1,.20):s.cylinder('details','hanging_kitchen_utensil',[x-1.70,yy,1.32],[x-1.70,yy,1.67],.018,'metal',collision=False)
    # White service door with round inspection window observed in N017/N018.
    yy=4.1
    s.cylinder('details','service_door_porthole_rim',[x+.125,yy,1.64],[x+.14,yy,1.64],.135,'metal',collision=False)
    s.cylinder('details','service_door_porthole',[x+.141,yy,1.64],[x+.15,yy,1.64],.112,'glass',collision=False)


def cafe(s,layout):
    c=layout['cafe'];x=c['counter_x'];a,b=c['counter_y'];z=c['canopy_z'];p,q,r,t=c['canopy_bounds']
    s.box('roof','acoustic_cafe_canopy',[(p+q)/2,(r+t)/2,z+.075],[q-p,t-r,.15],'oak',collision=False,group=4)
    s.quad('roof','perforated_cafe_soffit',[[p,t,z],[q,t,z],[q,r,z],[p,r,z]],'acoustic',repeat=((q-p)/2.0,(t-r)/2.0),group=4)
    # Open wood-backed bar is separate from the opposite glazed kitchen.
    back=c['bar_back_x'];ba,bb=c['bar_back_y'];s.box('architecture','bar_wood_back',[back,(ba+bb)/2,1.55],[.12,bb-ba,3.1],'oak')
    h=c['counter_height'];counter_end=b-1.32
    s.box('furniture','bar_front',[x,(a+counter_end)/2,h/2],[.22,counter_end-a,h],'white')
    s.box('furniture','black_bar_worktop',[x+.16,(a+counter_end)/2,h],[.83,counter_end-a+.10,.045],'black')
    for yy in np.arange(a,counter_end,.85):s.box('details','bar_panel_joint',[x-.115,yy,.49],[.004,.012,.90],'plaster',collision=False)
    # Recess the fridge face behind the counter line, as seen from the parking aisle.
    cy=b-.66;fx=c['fridge_front_x']+.50
    s.box('furniture','tall_fridge_back',[fx+.22,cy,1.10],[.06,1.15,2.20],'metal')
    s.box('details','fridge_inner_liner',[fx+.18,cy,1.10],[.012,1.03,1.95],'white',collision=False)
    for yy in [cy-.575,cy+.575]:s.box('furniture','tall_fridge_side',[fx-.10,yy,1.10],[.70,.045,2.20],'metal')
    for zz in [.1,2.17]:s.box('furniture','tall_fridge_cap',[fx-.10,cy,zz],[.70,1.15,.10],'metal')
    for yy in [cy-.29,cy+.29]:
        s.box('furniture','fridge_door_glass',[fx-.46,yy,1.17],[.012,.54,1.77],'glass')
        for y in [yy-.28,yy+.28]:s.box('details','fridge_door_mullion',[fx-.475,y,1.16],[.025,.024,1.83],'metal',collision=False)
        s.cylinder('details','fridge_pull',[fx-.50,yy-.20,.90],[fx-.50,yy-.20,1.43],.012,'metal',collision=False)
    s.box('details','fridge_lower_vent',[fx-.47,cy,.16],[.02,1.08,.24],'metal',collision=False)
    for yy in np.arange(cy-.52,cy+.52,.035):s.box('details','fridge_vent_slot',[fx-.486,yy,.16],[.003,.009,.16],'black',collision=False)
    for zz in [.55,.95,1.35,1.75]:s.box('details','empty_fridge_shelf',[fx-.11,cy,zz],[.59,1.05,.012],'metal',collision=False)
    # Actual photographed pastry stock resting on the bar worktop, flush with P03.
    yy=8.50;px=x+.20;s.box('furniture','pastry_case',[px-.02,yy,1.38],[.65,1.45,.68],'frame',rounding=.02)
    panel_x(s,'details','actual_pastries',px-.35,yy-.69,yy+.69,1.08,1.68,'pastry')
    s.box('details','pastry_glazing',[px-.357,yy,1.38],[.008,1.40,.62],'glass',collision=False)
    for zz in [1.12,1.37,1.63]:s.box('details','pastry_shelf_edge',[px-.365,yy,zz],[.015,1.40,.012],'metal',collision=False)
    # Counter appliances visible in N020, approximate solids with distinct form.
    s.box('details','cash_register',[x+.10,7.35,1.12],[.35,.39,.15],'black',collision=False,rounding=.018)
    s.box('details','register_display',[x+.05,7.35,1.38],[.045,.34,.23],'monitor_blue',collision=False,rounding=.01)
    s.box('details','microwave',[x+.46,6.8,1.20],[.40,.48,.30],'white',collision=False,rounding=.018)
    s.box('details','microwave_window',[x+.245,6.85,1.21],[.015,.29,.19],'black',collision=False)
    s.box('details','small_red_drinks_fridge',[back-.35,5.8,1.40],[.46,.60,.82],'red',collision=False,rounding=.025)
    s.box('details','red_fridge_window',[back-.59,5.8,1.45],[.012,.50,.62],'external_window',collision=False)
    for yy in [5.65,5.85,6.0]:s.cylinder('details','cups_at_bar',[x+.10,yy,1.05],[x+.10,yy,1.25],.045,'white',collision=False)
    for xx in [-3.1,-.3,2.5]:
        for yy in [4.6,7.4,10.1]:
            s.cylinder('roof','recessed_downlight',[xx,yy,z-.01],[xx,yy,z-.035],.073,'lamp',collision=False,group=4)
        for yy in [5.7,9.0]:
            s.box('roof','square_air_diffuser',[xx,yy,z-.025],[.40,.40,.025],'white',collision=False,group=4)
            for angle in np.linspace(0,math.tau,16,endpoint=False):
                s.cylinder('roof','diffuser_radial_slot',[xx+.03*math.cos(angle),yy+.03*math.sin(angle),z-.041],[xx+.15*math.cos(angle+.18),yy+.15*math.sin(angle+.18),z-.041],.007,'metal',collision=False,group=4)
    # Three tapered pendant shades observed above the bar.
    for yy in [5.3,6.9,8.5]:
        s.cylinder('details','bar_pendant_wire',[x-.05,yy,z],[x-.05,yy,2.62],.003,'metal',collision=False)
        vertices=[];faces=[]
        for h,rad in [(0,.032),(-.12,.06),(-.28,.17)]:
            for a0 in np.linspace(0,math.tau,24,endpoint=False):vertices.append([rad*math.cos(a0),rad*math.sin(a0),h])
        for k in range(2):
            for j in range(24):i=k*24+j;n=k*24+(j+1)%24;faces.extend([(i,n,n+24),(i,n+24,i+24)])
        for j in range(1,23):faces.extend([(0,j+1,j),(48,48+j,48+j+1)])
        mesh=s.mesh('tapered_pendant',lambda p:write_obj(p,vertices,faces))
        ET.SubElement(s.world('details'),'geom',name=s._name('bar_pendant'),type='mesh',mesh=mesh,pos=vec([x-.05,yy,2.62]),material='hm_chair',group='1',contype='0',conaffinity='0')
        s.cylinder('details','pendant_light_disk',[x-.05,yy,2.33],[x-.05,yy,2.32],.15,'lamp',collision=False)


def vending(s,layout):
    x=layout['vending']['x'];ys=layout['vending']['y']
    for i,(yy,w,depth) in enumerate(zip(ys,layout['vending']['widths'],layout['vending']['depths'])):
        atype='vending_coffee' if i==0 else 'vending_snack'
        vm=s.object_body(atype,atype,[x,yy,0],0)
        front=depth/2+.009
        s.box('furniture','vending_machine',[0,0,.99],[depth,w,1.98],'frame',rounding=.02,parent=vm)
        if i==0:
            s.quad('furniture','coffee_front_correct_orientation',[[front,-w/2+.025,.06],[front,w/2-.025,.06],[front,w/2-.025,1.94],[front,-w/2+.025,1.94]],'coffee_face',parent=vm)
        else:
            s.quad('furniture','reflection_free_real_stock',[[front,-w/2+.04,.40],[front,w*.22,.40],[front,w*.22,1.88],[front,-w/2+.04,1.88]],'snack_stock',parent=vm)
            s.quad('furniture','actual_machine_controls',[[front+.003,w*.23,.08],[front+.003,w/2-.025,.08],[front+.003,w/2-.025,1.93],[front+.003,w*.23,1.93]],'snack_controls',parent=vm)
            s.box('furniture','snack_collection_tray',[front+.02,-.11,.28],[.025,.62,.15],'black',collision=False,rounding=.015,parent=vm)
        for y in [-w/2,w/2]:s.box('furniture','vending_trim',[front,y,1.0],[.025,.028,1.98],'metal',collision=False,parent=vm)
    # Stored queue posts are a compact row parallel to the end wall, not a queue
    # extending into the cafeteria/WC corridor.
    for idx,yy in enumerate(layout['vending']['queue_post_y']):
        qp=s.object_body('queue_post',f'stored_queue_post_{idx}',[x+.02,yy,0],0)
        s.cylinder('furniture','stored_queue_post',[0,0,.025],[0,0,.93],.025,'frame',parent=qp)
        s.cylinder('furniture','stored_queue_base',[0,0,.006],[0,0,.026],.14,'frame',parent=qp)


def exterior(s,layout):
    e=layout['envelope'];lo,hi=e['ymin'],e['ymax'];module='exterior'
    def box(name,p,d,mat):s.box(module,name,p,d,mat,collision=False,group=5)
    def cyl(name,a,b,r=.018,mat='frame'):s.cylinder(module,name,a,b,r,mat,collision=False,group=5)
    # Forecourt on high-Y facade: landing and a long shallow accessible ramp.
    box('high_paved_landing',[8.5,hi+.9,-.08],[31,1.8,.12],'courtyard')
    box('real_parking_court',[8.5,hi+25,-1.28],[65,50,.12],'asphalt')
    for yy,z0,z1 in [(hi+2.6,-.02,-.58),(hi+4.4,-.58,-1.16)]:
        x0,x1=-5,22
        s.quad(module,'ramp_surface',[[x0,yy-.65,z0],[x1,yy-.65,z1],[x1,yy+.65,z1],[x0,yy+.65,z0]],'courtyard',repeat=(13,1),group=5)
        for y in [yy-.72,yy+.72]:
            cyl('ramp_handrail',[x0,y,z0+.96],[x1,y,z1+.96]);cyl('ramp_midrail',[x0,y,z0+.52],[x1,y,z1+.52],.013)
            for x in np.arange(x0,x1,1.8):
                z=z0+(x-x0)/(x1-x0)*(z1-z0);cyl('ramp_post',[x,y,z],[x,y,z+.96],.019)
    for x in np.arange(-4,23,2.0):
        cyl('red_white_bollard',[x,hi+6,-1.17],[x,hi+6,-.50],.025,'white')
        for z in [-1.03,-.83,-.63]:cyl('bollard_red_band',[x,hi+6,z],[x,hi+6,z+.08],.027,'red')
    for x in np.arange(-16,39,2.5):
        for yy in [hi+11,hi+21]:box('parking_white_line',[x,yy,-1.211],[.055,4.4,.003],'white')
    for yy in [hi+8.8,hi+13.2,hi+18.8,hi+23.2]:box('parking_row_end',[10,yy,-1.21],[52,.055,.003],'white')
    # Observed zebra crossing beside the bollards. Location/width approximate.
    for xx in np.arange(14,24,.75):box('parking_crossing',[xx,hi+6.6,-1.208],[.38,1.9,.004],'white')
    # Observed gravel slope and orange construction barrier; no buildings made
    # from lidar reflections or a repeated synthetic skyline.
    s.quad(module,'surveyed_visual_gravel_talus',[[-12,hi+14,-1.20],[13,hi+14,-1.20],[13,hi+23,2.5],[-12,hi+23,2.5]],'gravel',repeat=(14,4),group=5)
    box('orange_barrier',[.5,hi+13.8,-.52],[25,.10,1.15],'barrier')
    for z in np.arange(-1.0,0,.15):box('orange_barrier_rib',[.5,hi+13.73,z],[25,.025,.02],'barrier')
    for x in [-10,-4,2,8,14]:
        box('observed_pale_green_steel_post',[x,hi+23.8,3.55],[.14,.14,3.1],'pale_steel')
        if x<14:cyl('observed_structure_brace',[x,hi+23.8,2.1],[x+6,hi+23.8,5.1],.035,'pale_steel')
    box('observed_green_beam',[2,hi+23.8,5.12],[25,.14,.18],'pale_steel')
    # Thin actual parking lamps visible in U02. No invented facade/skyline.
    for xx,yy in [(10,hi+16),(27,hi+20)]:
        cyl('observed_parking_lamp_pole',[xx,yy,-1.2],[xx,yy,6.2],.035,'metal')
        for dx,dy in [(-.6,0),(.6,0),(0,.5)]:
            cyl('parking_lamp_arm',[xx,yy,6.2],[xx+dx,yy+dy,6.10],.02,'metal')
            box('parking_lamp_head',[xx+dx,yy+dy,6.08],[.38,.13,.06],'metal')
    # Neutral horizon: no building cards, repeated facades or urban masses.
    # Opposite facade: paved pedestrian court, academic brick elevation visible
    # in N013 and its real photographic background viewed through cafe doors.
    box('low_paved_court',[8,lo-25,-.09],[65,50,.12],'courtyard')
    # The unmeasured academic facade is deliberately omitted in this revision.
    for x in [-1,4,9,14,19]:
        cyl('pedestrian_handrail',[x,lo-1.3,.80],[x,lo-5.8,.40],.018,'metal')
        for y in np.arange(lo-5.8,lo-1.2,1):cyl('pedestrian_rail_post',[x,y,-.02],[x,y,.80-(lo-1.3-y)/4.5*.4],.018,'metal')
    box('observed_pedestrian_side_fence',[-10,lo-20,1.4],[.10,27,2.8],'corten')
    for y in np.arange(lo-9,lo-32,-3):
        box('observed_bench_seat',[-9.35,y,.34],[1.25,2.0,.08],'oak')
        for yy in [y-.65,y+.65]:box('bench_support',[-9.35,yy,.13],[.20,.12,.34],'concrete')
    # Plain distant paving and sky, without an invented urban horizon.


def washrooms(s,layout):
    # Portal flush with timber face; open white leaves and fixtures are entirely
    # INSIDE the pod. No hinged volume or handle projects into either corridor.
    pod=layout['wood_pod'];a,b=pod['wc_openings'][0]
    for number,(entry,direction) in enumerate([(pod['wall_y'],1),(pod['rear_wall_y'],-1)],1):
        inside=entry+direction*.10;back=entry+direction*1.35;cy=(inside+back)/2
        for xx in [a,b+.25]:s.box('architecture','wc_inner_jamb',[xx,cy,1.12],[.06,abs(back-inside),2.24],'wc_tile')
        s.box('architecture','wc_inner_back',[(a+b+.25)/2,back,1.12],[b-a+.31,.08,2.24],'wc_tile')
        s.quad('details','wc_recess_floor',[[a,entry,.004],[b+.25,entry,.004],[b+.25,back,.004],[a,back,.004]],'wc_tile',repeat=(2,2))
        # Static inward-open leaf: width runs along the vestibule depth.
        leaf_x=a+.035 if direction>0 else b-.035
        s.box('architecture',f'wc{number}_inward_open_leaf',[leaf_x,inside+direction*.44,1.02],[.04,.86,2.04],'white')
        s.cylinder('details','wc_inside_handle',[leaf_x+.03,inside+direction*.72,.97],[leaf_x+.055,inside+direction*.72,.97],.025,'metal',collision=False)
        for xx in [a+.35,b+.03]:
            yy=back-direction*.30;s.cylinder('furniture','pedestal_sink',[xx,yy,.015],[xx,yy,.73],.085,'white')
            ET.SubElement(s.world('furniture'),'geom',name=s._name('white_washbasin'),type='ellipsoid',pos=vec([xx,yy,.77]),size='.225 .175 .065',material='hm_white',group='1',contype='0',conaffinity='0')
            ET.SubElement(s.world('collision'),'geom',name=s._name('white_washbasin_col'),type='box',pos=vec([xx,yy,.77]),size='.225 .175 .065',**s.collision_attrs())
            ET.SubElement(s.world('details'),'geom',name=s._name('basin_shaded_well'),type='ellipsoid',pos=vec([xx,yy,.827]),size='.16 .115 .012',material='hm_chair',group='1',contype='0',conaffinity='0')
            s.cylinder('details','basin_faucet',[xx,yy+direction*.12,.80],[xx,yy+direction*.12,.98],.011,'metal',collision=False)
            s.box('details','soap_dispenser',[xx,back-direction*.055,1.22],[.10,.07,.17],'black',collision=False,rounding=.02)
        s.box('details','observed_wc_bin',[b+.14,back-direction*.30,.22],[.22,.24,.43],'black',rounding=.04)
        s.box('details','wc_hand_dryer',[b+.12,back-direction*.06,1.42],[.22,.09,.28],'black',collision=False,rounding=.03)
        # Real N038 WC flag: silver plate perpendicular to the timber wall.
        yc=entry-direction*.18;xc=b+.13 if direction>0 else a-.13
        s.box('details','wc_flag_plate',[xc,yc,2.27],[.018,.34,.30],'metal',collision=False)
        for side in [-1,1]:panel_x(s,'details','real_wc_flag',xc+side*.010,yc-.165,yc+.165,2.125,2.415,'wc',positive=side>0)
        s.box('details','wc_pir_sensor',[b-.18 if direction>0 else a+.18,entry-direction*.09,2.45],[.09,.06,.10],'white',collision=False,rounding=.02)
