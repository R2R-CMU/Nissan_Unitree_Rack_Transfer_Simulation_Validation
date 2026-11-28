"""Estimate the smallest in-plane dock shift for an upper-pocket wrist target."""
from pathlib import Path
import json
import sys

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from reach_check import sample
from sim_kitting.fullstack.compact_cell import YAW


def evaluate(snapshot):
    p = snapshot['policy']
    fk = mujoco.MjData(p.model)
    fk.qpos[:] = p.data.qpos
    initial_xy = fk.qpos[:2].copy()
    yaw = YAW['target']
    rack_rotation = np.array([[np.cos(yaw),-np.sin(yaw)], [np.sin(yaw),np.cos(yaw)]])
    lo,hi = p.limits[:,0]+.002,p.limits[:,1]-.002
    goal, rotation = snapshot['goal'], snapshot['rotation']

    def error(parameters):
        fk.qpos[p.arm_q] = parameters[:7]
        fk.qpos[:2] = initial_xy+rack_rotation@parameters[7:]
        mujoco.mj_kinematics(p.model,fk)
        arm_rotation = fk.site_xmat[p.tool_id].reshape(3,3)
        return fk.site_xpos[p.tool_id]-goal, Rotation.from_matrix(rotation.T@arm_rotation).as_rotvec()

    def residual(parameters):
        position, angle = error(parameters)
        return np.r_[position,.24*angle,.065*parameters[7:]]

    rows=[]
    for seed in (snapshot['command'],fk.qpos[p.arm_q].copy(),(lo+hi)*.5):
        init=np.r_[np.clip(seed,lo,hi),0.,0.]
        sol=least_squares(residual,init,bounds=(np.r_[lo,-.15,-.22],np.r_[hi,.15,.22]),max_nfev=200)
        dp,dr=error(sol.x)
        rows.append(dict(rack_shift_mm=np.round(sol.x[7:]*1000,1).tolist(),
                         position_error_mm=round(float(np.linalg.norm(dp)*1000),2),
                         orientation_error_deg=round(float(np.rad2deg(np.linalg.norm(dr))),2)))
    return dict(scope='Kinematics only, from robot calibration and recorded head/encoder/IMU packets. No clearance or walking result.',
                sim_seconds=float(p.clock), solutions=rows)


if __name__=='__main__':
    folder,out=map(Path,sys.argv[1:])
    result=evaluate(sample(folder))
    out.write_text(json.dumps(result,indent=2)+'\n')
    print(result)
