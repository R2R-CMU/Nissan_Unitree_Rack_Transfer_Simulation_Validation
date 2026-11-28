"""Measure front-guide interference and settling using only the receiving cell and hatch."""
import argparse
from copy import deepcopy
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from .compact_job import placement_rotation
from .onboard_fixture import clear_hatch_flange
from .onboard_state import quaternion,rotation
from .compact_cell import cell,local,rz,YAW


def make_fixture(xml):
    root=ET.fromstring(xml)
    scene=ET.fromstring('<mujoco><compiler angle="radian"/><option timestep=".002" integrator="implicitfast" iterations="35" cone="elliptic"/><worldbody/></mujoco>')
    world=scene.find('worldbody')
    ET.SubElement(world,'geom',name='floor',type='plane',size='4 4 .1',
                  contype='8',conaffinity='23',friction='.9 .005 .001')
    for node in root.findall(".//body[@name='target_cart']/geom"):
        if node.get('name','').startswith('target_cell') and int(node.get('contype','0')):
            world.append(deepcopy(node))
    part=deepcopy(root.find(".//body[@name='part_06']"))
    for geom in list(part.findall('geom')):
        if not int(geom.get('contype','0')):
            part.remove(geom)
    world.append(part)
    return mujoco.MjModel.from_xml_string(ET.tostring(scene,encoding='unicode'))


def roll_pitch(lateral,longitudinal):
    cx,cy=np.cos(np.deg2rad([lateral,longitudinal]))
    sx,sy=np.sin(np.deg2rad([lateral,longitudinal]))
    return np.array([[cy,sy*sx,sy*cx],[0,cx,-sx],[-sy,cy*sx,cy*cx]])


def check(xml):
    slot=9
    family='upper_hatch_finisher'
    goal=cell('target',slot)+np.array([.036,0,.019])
    desired=placement_rotation(family)
    report={}
    for option,scene in [('original',xml),('shortened',clear_hatch_flange(xml,{slot:family}))]:
        m=make_fixture(scene)
        d=mujoco.MjData(m)
        d.qpos[:3]=goal
        d.qpos[3:7]=quaternion(desired)
        mujoco.mj_forward(m,d)
        interference=[]
        for contact in d.contact[:d.ncon]:
            if contact.dist < -1e-5:
                interference.append(dict(surfaces=[m.geom(int(g)).name for g in contact.geom],
                                         depth_mm=round(-1000*contact.dist,3)))
        cases=[]
        # Independent of the task policy. A freely falling panel is released
        # 30 mm above its design pose with measured-scale approach errors.
        for x,y,angle in product((-.015,0.,.015),(-.012,0.,.012),(-8,0,8)):
            mujoco.mj_resetData(m,d)
            d.qpos[:3]=goal+[x,y,.030]
            d.qpos[3:7]=quaternion(roll_pitch(angle,0.)@desired)
            mujoco.mj_forward(m,d)
            for _ in range(750):
                mujoco.mj_step(m,d)
            mujoco.mj_forward(m,d)
            att=d.body('part_06').xmat.reshape(3,3)
            err=np.linalg.norm(d.qpos[:3]-goal)
            angle_error=np.rad2deg(np.arccos(np.clip((np.trace(desired.T@att)-1)/2,-1,1)))
            tilt=abs(np.rad2deg(np.arcsin(np.clip(att[2,2],-1,1))))
            rest=np.linalg.norm(d.qvel[:3])<.025 and np.linalg.norm(d.qvel[3:6])<.15
            supported=any(any(m.geom(int(g)).name.startswith(('target_cell10_shelf','target_cell10_dunnage'))
                              for g in c.geom) for c in d.contact[:d.ncon])
            cases.append(dict(initial_offset_mm=[round(1000*x),round(1000*y)],initial_roll_deg=angle,
                              error_mm=round(1000*err,2),angle_deg=round(angle_error,2),
                              retained=bool(supported and err<.05 and angle_error<=20 and tilt<=15 and rest)))
        report[option]=dict(nominal_interference=interference,retained=sum(r['retained'] for r in cases),
                            cases=cases)
    return report


def replay_seating(xml,trajectory):
    """Measure actual trim/receiver contacts from an archived G1 simulation trace."""
    root=ET.fromstring(xml)
    address=0
    for node in root.find('worldbody').iter():
        if node.tag not in ('joint','freejoint'):
            continue
        if node.get('name')=='part_06_free':
            break
        kind=node.get('type','free' if node.tag=='freejoint' else 'hinge')
        address+=dict(free=7,ball=4).get(kind,1)
    else:
        raise ValueError('The saved plant is missing the hatch free joint.')
    m=make_fixture(xml)
    d=mujoco.MjData(m)
    desired=placement_rotation('upper_hatch_finisher')
    goal=cell('target',9)+[.036,0,.019]
    rack=rz(YAW['target'])
    contacts=[]
    with np.load(trajectory,allow_pickle=False) as trace:
        indices=sorted(set(np.flatnonzero(trace['phase'][1:]!=trace['phase'][:-1])+1)|{len(trace['phase'])-1})
        for index in indices:
            if trace['phase'][index] not in ('insert','lower','open','withdraw','verify_placement','placement_unverified_by_camera'):
                continue
            q=trace['qpos'][index,address:address+7]
            attitude=rack.T@rotation(q[3:7])
            d.qpos[:3]=local('target',q[:3])
            d.qpos[3:7]=quaternion(attitude)
            mujoco.mj_forward(m,d)
            pairs=set()
            for c in d.contact[:d.ncon]:
                names=tuple(m.geom(int(g)).name for g in c.geom)
                if any(n.startswith('part_06') for n in names):
                    pairs.add(names)
            ang=np.rad2deg(np.arccos(np.clip((np.trace(desired.T@attitude)-1)/2,-1,1)))
            contacts.append(dict(t_s=round(float(trace['time'][index]),3),phase=str(trace['phase'][index]),
                                 angle_error_deg=round(float(ang),2),
                                 offset_in_rack_mm=(1000*(d.qpos[:3]-goal)).round(2).tolist(),
                                 rack_contacts=sorted(pairs)))
    return dict(trajectory_sha256=sha256(trajectory.read_bytes()).hexdigest(),samples=contacts)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene',type=Path)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--trajectory',type=Path)
    args=parser.parse_args()
    xml=args.scene.read_text()
    output=dict(source_scene_sha256=sha256(args.scene.read_bytes()).hexdigest(),
                probe='Separate passive hatch release test in destination cell 10 of the supplied proxy rack',
                physics_version=mujoco.__version__,fixtures=check(xml))
    if args.trajectory:
        output['archived_g1_transfer']=replay_seating(xml,args.trajectory)
    args.out.write_text(json.dumps(output,indent=2)+'\n')
