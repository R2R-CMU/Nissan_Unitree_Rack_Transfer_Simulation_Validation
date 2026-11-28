"""Offline rigid sweep of photographed grasp and measured part through original D03 guides."""
import argparse,json
from pathlib import Path
import mujoco as mj
import numpy as np
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz

def check(folder):
    m=mj.MjModel.from_xml_path(str(folder/'scene.xml'))
    d=mj.MjData(m);trace=np.load(folder/'trajectory.npz')
    i=np.flatnonzero(trace['phase']=='open')[0]-1
    d.qpos[:]=trace['qpos'][i];mj.mj_kinematics(m,d)
    body=m.body('part_03').id; goal,R=target_point(m,body,2,'upper_hatch_finisher')
    ids=list(range(m.ngeom));rack=[g for g in ids if m.geom(g).name.startswith(('target_cell02_','target_cell03_','target_cell04_','target_crossmember','target_rail')) and m.geom_contype[g]]
    group={g:'part' if m.geom_bodyid[g]==body else 'hand' for g in ids if m.geom_contype[g] and (m.geom_bodyid[g]==body or m.body(m.geom_bodyid[g]).name.startswith(('right_wrist_yaw_link','right_hand_')))}
    p0=d.xpos[body].copy();r0=d.xmat[body].copy().reshape(3,3)
    geometries=np.array(list(group))
    P=(d.geom_xpos[geometries]-p0)@r0
    Q=np.array([r0.T@x.reshape(3,3) for x in d.geom_xmat[geometries]])
    zoom=rz(YAW['target'])
    # Only fixed tool and load are moved. The arm-reach tests live in inspect_d03_descent.py.
    cases=0;part_free=[];whole_free=[]
    for yaw in [-10.,0.,10.]:
        a=rz(np.deg2rad(yaw))@R
        rest=P@a.T;rotation=(a@Q).reshape(-1,9)
        # With orientation fixed, centers and x/y broad-phase distances can be cached.
        for x in range(-45,46,5):
            for y in range(-45,46,5):
                if np.hypot(x,y)>=50:continue
                cases+=1;origin=goal+zoom@np.array([x/1000,y/1000,0])
                centers=origin+rest;d.geom_xmat[geometries]=rotation
                offsets=np.linalg.norm(centers[:,None,:2]-d.geom_xpos[rack][None,:,:2],axis=2)
                pairs=np.argwhere(offsets<=m.geom_rbound[geometries,None]+m.geom_rbound[rack]+.002)
                invalid=set()
                for z in np.r_[np.arange(68.,0.,-4.),0.]:
                    d.geom_xpos[geometries]=centers+[0,0,z/1000]
                    for ai,bi in pairs:
                        g,h=geometries[ai],rack[bi];label=group[g]
                        if label in invalid:continue
                        if abs(d.geom_xpos[g,2]-d.geom_xpos[h,2])>m.geom_rbound[g]+m.geom_rbound[h]+.002:continue
                        sep=mj.mj_geomDistance(m,d,g,h,.005,None)
                        if sep<-.0005:invalid.add(label)
                    if len(invalid)==2:break
                if 'part' not in invalid:part_free.append((x,y,yaw))
                if not invalid:whole_free.append((x,y,yaw))
    part_free.sort(key=lambda q:q[0]**2+q[1]**2+q[2]**2)
    whole_free.sort(key=lambda q:q[0]**2+q[1]**2+q[2]**2)
    return dict(run=folder.name,total=cases,part_clear=len(part_free),closed_hand_and_part_clear=len(whole_free),
                closest_part_clear=part_free[:8],closest_hand_and_part_clear=whole_free[:8],
                scope='Rigid probe: test part and recorded closed right hand at exact seating height, across 0–68 mm descent in 4 mm steps. 5 mm horizontal grid, yaw -10/0/+10°, inside 50 mm radial horizontal error. Report candidates without geometric overlap deeper than 0.5 mm into D02/D03/D04 receiver solids or crossmembers/rails. [x inward mm,y lateral mm,yaw degrees]. A clear probe does not establish IK, support after release or dynamics.')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archive',type=Path);p.add_argument('output',type=Path);a=p.parse_args();a.output.write_text(json.dumps(check(a.archive),indent=2)+'\n')
