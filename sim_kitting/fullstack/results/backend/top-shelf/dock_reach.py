"""Check top-row reach using only dock positions allowed by the original navigation map."""
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from reach_check import sample
from sim_kitting.fullstack.compact_cell import local, world


def solve(snapshot):
    p = snapshot['policy']
    fk = mujoco.MjData(p.model)
    fk.qpos[:] = p.data.qpos
    base = local('target', fk.qpos[:3])
    # Reserve 10 mm inside the original planner's footprint clearance at the dock.
    allowed = [dx for dx in np.arange(0.,.151,.001)
               if p.nav.map.free(world('target',base + [dx+.010,0.,0.])[:2])]
    forward = max(allowed,default=0.)
    waist_ids=[p.model.joint('waist_'+j+'_joint').qposadr[0] for j in ('yaw','roll','pitch')]
    measured_waist = fk.qpos[waist_ids].copy()
    # Restrict torso roll and pitch during loaded manipulation.
    waist_lo=np.deg2rad([-20,-8,-16])
    waist_hi=np.deg2rad([20,8,16])
    lo,hi=p.limits[:,0]+.002,p.limits[:,1]-.002
    lower=np.r_[lo,waist_lo,-.05,-.15]
    upper=np.r_[hi,waist_hi,forward,.15]
    def errors(q):
        fk.qpos[p.arm_q]=q[:7]
        fk.qpos[waist_ids]=q[7:10]
        fk.qpos[:2]=world('target',base+np.r_[q[-2:],0.])[:2]
        mujoco.mj_kinematics(p.model,fk)
        delta=fk.site_xpos[p.tool_id]-snapshot['goal']
        angle=Rotation.from_matrix(snapshot['rotation'].T@fk.site_xmat[p.tool_id].reshape(3,3)).as_rotvec()
        return delta,angle
    def residual(q):
        delta,angle=errors(q)
        return np.r_[delta,.24*angle,.04*q[-2:],.012*(q[7:10]-measured_waist)]
    rows=[]
    for name,arm in [('command',snapshot['command']),('measured',p.data.qpos[p.arm_q]),('midrange',(lo+hi)*.5)]:
        q=least_squares(residual,np.clip(np.r_[arm,measured_waist,0,0],lower,upper),bounds=(lower,upper),max_nfev=200).x
        delta,angle=errors(q)
        station=base+np.r_[q[-2:],0.]
        rows.append(dict(seed=name,error_mm=round(1000*float(np.linalg.norm(delta)),2),
                         angle_deg=round(float(np.rad2deg(np.linalg.norm(angle))),2),
                         base_xy_m=station[:2].round(4).tolist(),map_clear=bool(p.nav.map.free(world('target',station)[:2])),
                         waist_deg=np.rad2deg(q[7:10]).round(2).tolist(),arm_deg=np.rad2deg(q[:7]).round(2).tolist()))
    return dict(scope='Robot-only joint model with original navigation footprint. These are endpoint fits, not collision or gait tests.',
                t=float(p.clock),max_forward_mm=round(forward*1000,2),solutions=rows)


if __name__=='__main__':
    folder,out=map(Path,sys.argv[1:])
    result=solve(sample(folder));out.write_text(json.dumps(result,indent=2)+'\n');print(result)
