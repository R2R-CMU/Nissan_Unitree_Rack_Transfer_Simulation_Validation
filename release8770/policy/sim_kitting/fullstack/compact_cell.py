"""Two perpendicular, lockable carts with thirty physical front-loading pockets."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

from ..physics.industrial_cell import make_workpiece, MOUTH_X
from ..physics.scene import PARTS, RACK_X, SHELF_Z, _camera, _geom, nums
from . import navigation as nav
from .physics import make_scene, rz
from .nissan_parts import register_nissan_parts
from .robot_self_contact import enable_arm_body_contacts

COLS=5
ROWS=3
ORIGIN={'source':np.array([0.,0.,0.]),'target':np.array([-.12,1.70,0.])}
YAW={'source':0.,'target':math.pi/2}
PITCH={'source':.31,'target':.225}
# Fixture change (stock-midrack-dd): destination row pitch 250 mm instead of 308 mm, putting the rows at 1.123,
# 0.873 and 0.623 m instead of 1.181, 0.873 and 0.565 m. With 308 mm the top row was above and the bottom row below
# the band the standing G1 serves reliably; 194 mm (stock-evenrack-dc) left no room for the hand above the part
# (see mechanism/README.md, 2026-11-30).
HEIGHT={'source':.194,'target':.250}
REAR=.64
SEQUENCE=(7,8,6,4,5,3,10,11,9,1,2,0,13,14,12)
# Fixture/layout change (stock-rowfam-ez): one family per destination row - back doors on the top row, hatches in the
# middle, pillars on the bottom - instead of the mixed layout (7,8,6,5,9,4,10,11,12,1,2,0,13,14,3). In the mixed
# layout the bottom-row hatch pockets were never reached (the hand stays about 100 mm above the release point with
# the torso or part on the rack; mechanism/README.md, 2026-12-01). Each part keeps its source column where it can.
# The source rack and the order sequence are unchanged; the receivers follow the assignment automatically.
TARGETS=(12,8,1,14,5,3,10,6,4,11,7,0,13,9,2)
def cell(station,index):
    row,col=divmod(index,COLS)
    return np.array([RACK_X,(col-2)*PITCH[station],SHELF_Z+(1-row)*HEIGHT[station]])
def world(station,point):
    return np.asarray(point) @ rz(YAW[station]).T + ORIGIN[station]
def local(station,point):
    return (np.asarray(point)-ORIGIN[station]) @ rz(YAW[station])
def slot_name(station,index):
    return f'{station}_cell{index+1:02d}'
def _box(body,name,xyz,half,color):
    return _geom(body,name,xyz,half,color,type='box',contype='8',conaffinity='23',group='0',friction='.85 .008 .001')

def saddle_height(family):
    # Edge-on gravity puts the longest point of the web on the pocket floor.
    # Support the molded grasp boss at its own bottom edge in that orientation.
    sample=ET.Element('worldbody')
    make_workpiece(sample,'sample',family,0.)
    furthest=0.
    for g in sample.find('body').findall('geom'):
        if g.get('contype')!='2':continue
        x,y,z=np.fromstring(g.get('pos'),sep=' ')
        hx,hy,hz=np.fromstring(g.get('size'),sep=' ')
        yaw=np.fromstring(g.get('euler','0 0 0'),sep=' ')[2]
        furthest=max(furthest,y+abs(math.sin(yaw))*hx+abs(math.cos(yaw))*hy)
    return max(.006,furthest-PARTS[family]['half'][1]*.55-.003)

TARGET_TOP=1.48
def build_rack(parent,station,recipe=None):
    source=station=='source'
    body=ET.SubElement(parent,'body',name=station+'_cart',pos=nums(ORIGIN[station]),quat=nums([math.cos(YAW[station]/2),0,0,math.sin(YAW[station]/2)]))
    p,h=PITCH[station],HEIGHT[station]
    material=(.10,.115,.119,1) if source else (.40,.39,.37,1)
    x=(MOUTH_X+REAR)/2; depth=(REAR-MOUTH_X)/2
    for i in range(15):
        _,y,z=cell(station,i);name=slot_name(station,i)
        shelf_front=MOUTH_X if source else .350
        _box(body,name+'_shelf',[(shelf_front+REAR)/2,y,z-.0055],[(REAR-shelf_front)/2,p/2,.0055],material)
        _box(body,name+'_back',[REAR+.003,y,z+h/2],[.003,p/2,h/2],material)
        # Adjacent pockets share the side partition. All fifteen have physical
        # walls and a ceiling; a released part must rest on its own shelf.
        for side in ([-1,1] if i%COLS==4 else [-1]):
            front=MOUTH_X+.018 if source else .373
            _box(body,name+'_divider'+str(side),[(front+REAR)/2,y+side*p/2,z+h/2],[(REAR-front)/2,.003,h/2],material)
        if not source:
            # A passive V insert supports the molded web on both faces after
            # the hand opens. It begins behind the grasp boss and catches the
            # shorter hatch strip as well as the long pillar and back-door trim.
            hatch_pocket=recipe is not None and recipe.get(i)=='upper_hatch_finisher'
            guide_height=.074 if hatch_pocket else .032
            centerline=y-.039
            for k,side in enumerate((-1,1)):
                ET.SubElement(body,'geom',name=name+'_dunnage'+str(k),type='box',
                    pos=nums([.467,centerline+side*.025,z+guide_height]),
                    euler=nums([-side*.37,0,0]),size=nums([.072,.0035,.032]),
                    rgba='.28 .27 .25 1',contype='8',conaffinity='23',friction='.45 .008 .001',
                    solref='.014 1',group='0')
            if recipe is not None and i in recipe and not hatch_pocket:
                support=saddle_height(recipe[i])
                for k,side in enumerate((-1,1)):
                    ET.SubElement(body,'geom',name=name+'_saddle'+str(k),type='box',
                        pos=nums([RACK_X+.002,y+side*.025,z+support/2]),
                        size=nums([.014,.012,support/2]),rgba='.28 .27 .25 1',
                        contype='8',conaffinity='23',friction='.55 .008 .001',solref='.014 1',group='0')
        if i<COLS:
            # Fixture change (stock-opentop-fi): the destination rack's top is back at 1.48 m, where it was before the
            # rows were brought to 250 mm (stock-midrack-dd lowered it to 1.37 m with the top row). At 1.37 m the
            # frame's front top crossmember (underside 1.363 m) and the top-row ceiling stood 239 mm above the top
            # shelf: with the entry height that clears the pocket's guide rails, the wrist struck the crossmember
            # two seconds into insertion (mechanism/README.md, 2026-12-02). The top row is now open above the part.
            _box(body,name+'_roof',[x,y,(z+h if source else TARGET_TOP)-.004],[depth,p/2,.004],material)
        ET.SubElement(body,'site',name=f'{name}_mouth{i%3}',type='box',pos=nums([MOUTH_X,y,z+h/2-.004]),size=nums([.001,p/2-.004,h/2-.008]),rgba='0 0 0 0')
    return body

def fiducials(end_board=False):
    # Printed boards occupy the top rail and stationary aisle-side structure.
    result={}
    for station,ids in [('source',[100,101,102,103,104]),('target',[190,191,192,193,194])]:
        # Recess the five marks into the back of the upper pockets. A tag on
        # the lip leaves the head camera's field of view as the robot docks.
        for col,tag in enumerate(ids):
            result[tag]=(station,world(station,[REAR-.009,(col-2)*PITCH[station],
                                                1.188 if station=='source' else 1.26]))
        for col,tag in zip((-1.85,0.,1.85),[112,114,116] if station=='source' else [202,204,206]):
            result[tag]=(station,world(station,[.655,col*PITCH[station],1.64]))
    # A surveyed wall sign in the corner between the racks bridges the turn.
    result[30]=('source',np.array([.85,1.04,1.32]))
    if end_board:
        result[214]=('target',world('target',[.48,.72,1.20]))
    return result

def add_tags(root):
    for parent in root.iter():
        for node in list(parent):
            name=node.get('name','')
            if name.startswith('dock_tag_') or name in ('dock_rgb','nav_attitude','nav_left_foot','nav_right_foot'):
                parent.remove(node)
    table=fiducials(os.getenv('R2R_END_BOARD')=='1')
    nav.add_navigation_fixtures(root,{t:c for t,(_,c) in table.items()})
    for tag,(station,center) in table.items():
        geom=root.find(f".//geom[@name='dock_tag_{tag}']")
        right=rz(YAW[station]) @ np.array([0.,-1.,0.])
        geom.set('xyaxes',nums([*right,0,0,1]))
        bracket=root.find(f".//geom[@name='dock_tag_{tag}_bracket']")
        roof=1.25 if station=='source' else TARGET_TOP
        if tag==214:
            # A horizontal standoff bolts the printed marker to the cart's
            # outer panel. Both the steel bracket and backing plate collide.
            bracket.set('pos',nums(world(station,[.493,.641,1.20])))
            bracket.set('size',nums([.007,.086,.008]))
            bracket.set('euler',nums([0,0,YAW[station]]))
            bracket.set('contype','8');bracket.set('conaffinity','23')
            ET.SubElement(root.find('worldbody'),'geom',name='target_end_marker_backing',type='box',
                          pos=nums(world(station,[.486,.72,1.20])),size='.004 .050 .050',
                          euler=nums([0,0,YAW[station]]),rgba='.55 .56 .55 1',
                          contype='8',conaffinity='23',group='2')
        elif tag!=30 and center[2]>roof+.09:
            height=(center[2]-roof)/2
            bracket.set('pos',nums(center+rz(YAW[station])@np.array([.012,0,-height])))
            bracket.set('size',nums([.007,.008,height]))
        elif tag==30:
            bracket.set('pos',nums([center[0]+.015,center[1],center[2]/2]))
            bracket.set('size',nums([.012,.012,center[2]/2]))
        else:
            bracket.set('pos',nums(center+rz(YAW[station])@np.array([.012,0,-.055])))

def scene(stock,seed,arm_body_contact=True,recipe=None):
    register_nissan_parts()
    root=ET.fromstring(make_scene())
    root.set('model','G1 right-hand sequencing between compact perpendicular carts')
    from .head_camera import add_head_camera
    add_head_camera(root)
    wb=root.find('worldbody')
    for node in list(wb):
        if node.get('name') in ('part','source_rack','target_rack','supply_cart_frame','sequencing_dolly_frame'):
            wb.remove(node)
    s=build_rack(wb,'source');d=build_rack(wb,'target',recipe)
    from .compact_visuals import style_racks
    style_racks(root,s,d)
    # The stationary cart chassis and brake casters are real obstacles to the
    # robot. Give the visible structural primitives the rack collision masks.
    for rack in (s,d):
        for geom in rack.iter('geom'):
            name=geom.get('name','')
            if any(word in name for word in ('upright_', 'crossmember_', 'side_rail_', 'checker_plate_', 'side_canvas_', 'woven_apron','tire_')):
                geom.set('name',name.removeprefix('compact_'));geom.set('contype','8');geom.set('conaffinity','23');geom.set('friction','.85 .008 .001')
    rng=np.random.default_rng(seed)
    for i,family in enumerate(stock):
        _,y,z=cell('source',i);unit=f'part_{i+1:02d}'
        make_workpiece(wb,unit,family,y)
        body=wb.find(f"body[@name='{unit}']")
        pose=cell('source',i);pose[2]=z+PARTS[family]['half'][2]+.002
        pose[:2]+=rng.uniform([-.003,-.004],[.003,.004])
        body.set('pos',nums(pose));body.set('euler',nums([0,0,rng.uniform(-.025,.025)]))
    from .physics_flange import add_dots,mount_camera
    add_dots(root,stock);mount_camera(root)
    add_tags(root)
    if arm_body_contact:enable_arm_body_contacts(root)
    _camera(wb,'compact_overview',[-3.1,-1.5,1.85],[.05,.81,.72])
    _camera(wb,'compact_destination',[-2.3,.35,1.62],[-.12,1.98,.88])
    return ET.tostring(root,encoding='unicode')
