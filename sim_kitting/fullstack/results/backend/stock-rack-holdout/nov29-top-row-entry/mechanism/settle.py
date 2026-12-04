"""Scorer-side fixture diagnostic (CPU MuJoCo, no robot control, NOT a transfer): is the scored seated pose stable in each destination pocket?

Each part is set at the scorer's target pose (optionally perturbed and lifted a few mm), released, and simulated for 3 s.
"""
import json,sys
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import SEQUENCE,TARGETS,YAW
from sim_kitting.fullstack.physics import rz
import math
folder=Path(sys.argv[1]); register_nissan_parts()
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); order=json.loads((folder/'summary.json').read_text())['orders']
allorders=json.loads(Path(sys.argv[2]).read_text())['orders'] if len(sys.argv)>2 else None
fam={0:'back_door_finisher',1:'lh_upper_b_pillar',2:'upper_hatch_finisher'}
rng=np.random.default_rng(7)
def quat(R):
    q=np.empty(4); mujoco.mju_mat2Quat(q,R.ravel()); return q
res=[]
for src,dst in zip(SEQUENCE,TARGETS):
    unit=f'part_{src+1:02d}'; family=fam[src%3]; body=m.body(unit).id; adr=m.joint(unit+'_free').qposadr.item(); dof=m.joint(unit+'_free').dofadr.item()
    goal,desired=target_point(m,body,dst,family)
    prefix=f'target_cell{dst+1:02d}'
    supports=np.array([m.geom(g).name.startswith((prefix+'_saddle',prefix+'_dunnage',prefix+'_shelf')) for g in range(m.ngeom)])
    names=sorted({m.geom(g).name[len(prefix)+1:].rstrip('0123456789_') for g in range(m.ngeom) if m.geom(g).name.startswith(prefix)})
    out=[]
    for trial in range(5):
        d=mujoco.MjData(m); mujoco.mj_resetData(m,d); d.qpos[:]=m.qpos0
        # park the robot far from the racks; it is not controlled in this diagnostic
        d.qpos[0]=-3.; d.qpos[1]=-3.
        yaw=0 if trial==0 else rng.uniform(-6,6); off=np.zeros(3) if trial==0 else np.r_[rng.uniform(-.006,.006,2),0]
        R=desired@rz(np.deg2rad(yaw)) if trial else desired
        d.qpos[adr:adr+3]=goal+off+[0,0,.004]; d.qpos[adr+3:adr+7]=quat(R)
        mujoco.mj_forward(m,d)
        for _ in range(int(3./m.opt.timestep)): mujoco.mj_step(m,d)
        Rf=d.xmat[body].reshape(3,3); err=float(np.linalg.norm(d.xpos[body]-goal)); deg=math.degrees(math.acos(np.clip((np.trace(desired.T@Rf)-1)/2,-1,1)))
        tilt=abs(math.degrees(math.asin(np.clip((rz(-YAW['target'])@Rf)[2,2],-1,1))))
        pair=d.contact.geom[:d.ncon]; side=m.geom_bodyid[pair]==body; sel=(side[:,0]|side[:,1])&(d.contact.dist[:d.ncon]<=.0005)
        nb=np.where(side[sel,0],pair[sel,1],pair[sel,0]); nz=d.contact.frame[:d.ncon,2][sel]
        supported=bool(np.any(supports[nb]&(np.where(side[sel,0],-nz,nz)>.17)))
        seated=supported and err<.05 and deg<=20 and tilt<=15 and np.linalg.norm(d.qvel[dof:dof+3])<.025
        out.append((bool(seated),round(1000*err),round(deg),round(tilt)))
    res.append((dst+1,family[:10],sum(o[0] for o in out),out,names))
for dst,family,n,out,names in sorted(res):
    print(f'D{dst:02d} {family} stable {n}/5 (seated,err_mm,ang,tilt): {out} fixtures {names}')
