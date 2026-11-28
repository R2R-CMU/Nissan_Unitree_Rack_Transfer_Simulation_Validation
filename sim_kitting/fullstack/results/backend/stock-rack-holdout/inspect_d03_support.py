"""Offline part-only clearance and contact footprint at the installation pose and two edge offsets."""
import argparse,json
from pathlib import Path

import cv2
import mujoco as mj
import numpy as np

from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.physics import rz


def inspect(folder):
    m=mj.MjModel.from_xml_path(str(folder/'scene.xml'));d=mj.MjData(m)
    tr=np.load(folder/'trajectory.npz')
    d.qpos[:]=tr['qpos'][int(np.flatnonzero(tr['phase']=='open')[0])-1]
    b=m.body('part_03').id;j=m.joint('part_03_free').qposadr.item()
    rack=m.body('target_cart').id
    goal,R=target_point(m,b,2,'upper_hatch_finisher')
    def measure(x,y,angle,z):
        quat=np.empty(4);mj.mju_mat2Quat(quat,(rz(np.deg2rad(angle))@R).flatten())
        d.qpos[j:j+3]=goal+rz(YAW['target'])@np.array([x/1000,y/1000,z/1000]);d.qpos[j+3:j+7]=quat
        mj.mj_kinematics(m,d);mj.mj_comPos(m,d);mj.mj_collision(m,d)
        pairs,contacts={},[]
        for c in d.contact[:d.ncon]:
            a,h=c.geom
            if {m.geom_bodyid[a],m.geom_bodyid[h]}!={b,rack} or c.dist>=0:continue
            if m.geom_bodyid[a]==b:a,h=h,a;normal=-c.frame[:3]
            else:normal=c.frame[:3]
            key=(m.geom(h).name,m.geom(a).name)
            pairs[key]=max(-float(c.dist)*1000,pairs.get(key,0))
            if normal[2]>.8 and m.geom(a).name.startswith('target_cell03_'):
                contacts.append(c.pos[:2].copy())
        margin=None
        if len(contacts)>=3:
            hull=cv2.convexHull(np.array(contacts,dtype='float32'))
            margin=round(cv2.pointPolygonTest(hull,tuple(float(v) for v in d.xipos[b,:2]),True)*1000,2)
        return dict(contacts=[dict(part=k[0],fixture=k[1],penetration_mm=round(v,2)) for k,v in sorted(pairs.items(),key=lambda x:-x[1])],
                    supporting_contact_points=len(contacts),gravity_projection_margin_mm=margin)
    cases=[]
    for x,y,yaw in [(0,0,0),(-35,-5,10),(-45,0,0)]:
        rows={str(z):measure(x,y,yaw,z) for z in [68,62,50,40,30,20,10,2,0,-.25,-.5,-1,-2]}
        sweeps=[(height,measure(x,y,yaw,height)['contacts']) for height in np.arange(70.,-1.,-1.)]
        hit=next(((float(t),v[0]) for t,v in sweeps if v and v[0]['penetration_mm']>=.5),None)
        cases.append(dict(x_inward_mm=x,y_lateral_mm=y,yaw_deg=yaw,first_half_mm_overlap_during_lowering=hit,vertical_offsets=rows))
    return dict(run=folder.name,scope='Isolated part geometries at ideal installation orientation, original and alternate shelf. Penetration is geometric and not a force. For contact footprint, a positive COM margin is inside the polygon of upward (normal z above 0.8) D03 contact points. No simulation steps.',cases=cases)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('out',type=Path);parser.add_argument('runs',type=Path,nargs='+');a=parser.parse_args()
    a.out.write_text(json.dumps([inspect(f) for f in a.runs],indent=2)+'\n')
