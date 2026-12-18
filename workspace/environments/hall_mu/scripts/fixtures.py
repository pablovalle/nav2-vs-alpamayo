"""Photo-constrained reception and recycling station. All fine dimensions estimated.

Coordinates retain pass02's hall frame; these are not new surveyed measurements.
"""
import numpy as np
from architecture import panel_x, panel_y, beam


def parking_fire_equipment(s, layout):
    """Cabinet and wall-mounted extinguisher at the real parking-door pier."""
    pier = layout['glazing']['parking_fire_pier']
    face = layout['envelope']['ymax'] - .09
    cabinet_x = pier['start_x'] + .77
    extinguisher_x = pier['start_x'] + .26
    for z, height in ((.67, .49), (1.24, .60)):
        s.box('details','parking_fire_cabinet',[cabinet_x,face-.018,z],[.62,.036,height],'white')
        s.box('details','parking_fire_cabinet_handle',[cabinet_x-.21,face-.044,z+.04],
              [.045,.016,.075],'frame',collision=False)
    panel_y(s,'details','parking_fire_sign',face-.004,cabinet_x-.41,cabinet_x+.41,1.71,1.89,'fire_sign')
    s.box('details','parking_fire_alarm',[extinguisher_x,face-.025,.93],[.09,.05,.09],'black',collision=False)

    y = face - .105
    s.box('details','extinguisher_wall_bracket',[extinguisher_x,face-.071,.48],
          [.08,.14,.08],'metal',collision=False)
    s.cylinder('details','parking_extinguisher',[extinguisher_x,y,.18],[extinguisher_x,y,.63],.064,'red')
    s.cylinder('details','extinguisher_neck',[extinguisher_x,y,.63],[extinguisher_x,y,.69],
               .026,'red',collision=False)
    s.box('details','extinguisher_handle',[extinguisher_x+.015,y,.70],[.11,.04,.025],'black',collision=False)
    panel_y(s,'details','extinguisher_label',y-.065,extinguisher_x-.034,extinguisher_x+.034,.36,.53,'white')
    hose = [(extinguisher_x-.02,y,.68),(extinguisher_x-.11,y,.59),
            (extinguisher_x-.10,y,.48),(extinguisher_x-.055,y,.43)]
    for a,b in zip(hose,hose[1:]):
        s.cylinder('details','extinguisher_hose',a,b,.010,'black',collision=False)


def reception_recess(s, layout):
    r=layout['reception_recess'];x=r['back_x'];a,b=r['y'];h=r['height'];sa,sb=r['stair_y'];front=layout['reception']['wall_x']
    # Open public recess next to the OSB front, not the former blank wall.
    for lo,hi in [(a,sa),(sb,b)]:s.box('architecture','recess_back_pier',[x,(lo+hi)/2,h/2],[.13,hi-lo,h],'plaster')
    s.box('architecture','recess_stair_lintel',[x,(sa+sb)/2,2.77],[.13,sb-sa,.76],'plaster')
    for yy in [a,b]:s.box('architecture','recess_side_return',[(front+x)/2,yy,h/2],[x-front,.13,h],'plaster')
    # Continuous stone, with an explicit finite collider. UV follows hall metres.
    s.box('collision','reception_recess_floor_slab',[(front+x)/2,(a+b)/2,-.045],[x-front,b-a,.09],'floor')
    s.quad('architecture','recess_stone_finish',[[front,a,.004],[x,a,.004],[x,b,.004],[front,b,.004]],'recess_floor',uv_corners=[[front/1.2,a/1.2],[x/1.2,a/1.2],[x/1.2,b/1.2],[front/1.2,b/1.2]])
    # Narrow horizontal office window and service door, observed N005/N006.
    panel_x(s,'details','recess_horizontal_window',x-.072,4.95,6.15,1.18,1.64,'metal')
    panel_x(s,'details','recess_window_inner',x-.076,4.99,6.11,1.22,1.60,'white')
    for yy in [5.38,5.76]:s.box('details','recess_window_division',[x-.083,yy,1.41],[.02,.015,.39],'white',collision=False)
    panel_x(s,'details','recess_service_door',x-.076,4.08,4.86,.02,2.10,'white')
    s.box('details','recess_door_handle',[x-.11,4.28,1.01],[.05,.10,.018],'frame',collision=False)
    # Directory / purple information display, using only real unobstructed pixels.
    for name,y,z,w,hh,material in [('directory',7.75,1.12,.33,1.98,'recess_directory'),('purple_display',8.30,2.30,.53,.90,'recess_display')]:
        s.box('details','recess_'+name+'_frame',[x-.085,y,z],[.045,w+.035,hh+.035],'frame',collision=False)
        panel_x(s,'details','recess_'+name,x-.113,y-w/2,y+w/2,z-hh/2,z+hh/2,material)
    # Only the visible first flight is represented; no guessed upper stair plan.
    s.box('architecture','recess_stair_shadow',[x+.70,(sa+sb)/2,1.10],[.10,sb-sa,2.2],'wc_tile')
    for i in range(5):
        xx=x+.04+i*.12;zz=(i+1)*.15
        s.box('architecture','recess_visible_stair',[xx,(sa+sb)/2,zz/2],[.14,sb-sa-.10,zz],'concrete')
    s.cylinder('details','recess_stair_rail',[x+.03,sa+.08,.83],[x+.61,sa+.08,1.43],.018,'metal',collision=False)
    s.box('roof','recess_low_soffit',[(front+x)/2,(a+b)/2,h+.06],[x-front,b-a,.12],'ceiling_panel',collision=False,group=4)
    for yy in [4.5,6.8,9.0]:
        s.box('roof','recess_ceiling_strip',[(front+x)/2,yy,h-.10],[x-front-.15,.035,.025],'lamp',collision=False,group=4)
    # Exposed cylindrical duct at the opening, prominent in N005.
    dx=front-.15;z=3.45
    s.cylinder('roof','reception_cross_duct',[dx,a+.10,z],[dx,b-.15,z],.20,'duct',collision=False,group=4)
    s.cylinder('roof','reception_duct_cap',[dx,b-.15,z],[dx,b-.135,z],.20,'duct_cap',collision=False,group=4)
    for yy in np.arange(a+.15,b-.2,.20):s.cylinder('roof','recess_duct_seam',[dx,yy,z],[dx,yy+.006,z],.203,'metal',collision=False,group=4)


def bin_station(s, layout):
    r=layout['bin_station'];cx,cy=r['column_xy'];w=r['column_width'];h=layout['envelope']['ceiling_z']
    # N007's intermediate I column, absent from the previous approximate grid.
    s.box('architecture','bin_station_column_web',[cx,cy,h/2],[w,.055,h],'white')
    for yy in [cy-w/2+.018,cy+w/2-.018]:s.box('architecture','bin_station_column_flange',[cx,yy,h/2],[w,.036,h],'white')
    x,y=r['cabinet_x'],r['cabinet_y'];z0,z1=r['cabinet_z'];cw,cd=r['cabinet_width'],r['cabinet_depth'];split=.77
    s.box('details','station_fire_cabinet',[x,y,(z0+z1)/2],[cw,cd,z1-z0],'white')
    front=y-cd/2-.008
    for lo,hi in [(z0+.025,split-.008),(split+.008,z1-.025)]:
        s.box('details','station_fire_door',[x,front,(lo+hi)/2],[cw-.035,.013,hi-lo],'white',collision=False)
        # Thin frame lines and black recessed catches, not a floating small box.
        for xx in [x-cw/2+.018,x+cw/2-.018]:s.box('details','cabinet_edge',[xx,front-.009,(lo+hi)/2],[.005,.004,hi-lo],'metal',collision=False)
        s.box('details','cabinet_catch',[x+cw*.31,front-.012,lo+.19],[.048,.008,.035],'black',collision=False,rounding=.007)
    for lo,hi,mat in [(split+.24,split+.34,'cabinet_hose_icon'),(z0+.30,z0+.40,'cabinet_extinguisher_icon')]:panel_y(s,'details','cabinet_real_icon',front-.018,x+.12,x+.21,lo,hi,mat)
    s.box('details','cabinet_red_alarm',[x+.17,front-.03,.62],[.09,.055,.10],'red',collision=False)
    # Red riser secured to the column, not a loose extinguisher at floor level.
    px=cx-w*.44;py=cy-.18
    s.cylinder('details','station_red_riser',[px,py,.82],[px,py,h-.25],.021,'pipe_red',collision=False)
    for zz in [1.18,2.05,3.3]:s.box('details','riser_clamp',[px+.045,py,zz],[.11,.05,.025],'metal',collision=False)
    panel_y(s,'details','station_fire_sign',cy-.085,x-.38,x+.24,1.91,2.20,'fire_sign')
    # Collection box between column and bins as a proper object asset with collision.
    bx,by=r['collection_xy'];ww,dd,hh=.25,.26,.88
    cbox=s.object_body('collection_box','collection_box',[bx,by,0],0)
    for yy in [-dd/2,dd/2]:s.box('furniture','collection_box_side',[0,yy,hh/2],[ww,.012,hh],'white',collision=False,parent=cbox)
    for xx in [-ww/2,ww/2]:s.box('furniture','collection_box_end',[xx,0,hh/2],[.012,dd,hh],'white',collision=False,parent=cbox)
    s.quad('furniture','collection_real_print',[[-ww/2,-dd/2-.009,.02],[ww/2,-dd/2-.009,.02],[ww/2,-dd/2-.009,.84],[-ww/2,-dd/2-.009,.84]],'collection_label',parent=cbox)
    import xml.etree.ElementTree as ET
    from geometry import vec
    ET.SubElement(cbox,'geom',name=s._name('collection_box_col'),type='box',pos=vec([0,0,hh/2]),size=vec([ww/2,dd/2,hh/2]),**s.collision_attrs())
