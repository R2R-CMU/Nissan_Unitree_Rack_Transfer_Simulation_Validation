"""Check a top-slot wrist target against the robot-only model and its existing joint limits."""
import json
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from sim_kitting.fullstack import onboard_replay


class Captured(Exception):
    pass


def sample(folder):
    snapshot = {}
    factory = onboard_replay.sensor_policy

    def instrument(*args):
        p = factory(*args)
        solve = p._ik

        def observe(xyz, rotation, seed=None):
            q = solve(xyz,rotation,seed)
            if p.phase == 'insert' and p.stage_age >= 4.0:
                snapshot.update(policy=p,goal=xyz.copy(),rotation=rotation.copy(),command=q.copy())
                raise Captured
            return q

        p._ik = observe
        return p

    onboard_replay.sensor_policy = instrument
    try:
        onboard_replay.replay(folder)
    except Captured:
        pass
    finally:
        onboard_replay.sensor_policy = factory
    return snapshot


def evaluate(snapshot):
    p = snapshot['policy']
    fk = mujoco.MjData(p.model)
    fk.qpos[:] = p.data.qpos
    lower,upper = p.limits[:,0]+.002,p.limits[:,1]-.002
    current = p.data.qpos[p.arm_q].copy()
    goal, target = snapshot['goal'], snapshot['rotation']

    def errors(q):
        fk.qpos[p.arm_q] = q
        mujoco.mj_kinematics(p.model,fk)
        achieved = fk.site_xmat[p.tool_id].reshape(3,3)
        return fk.site_xpos[p.tool_id]-goal, Rotation.from_matrix(target.T @ achieved).as_rotvec()

    def residual(q):
        delta, angular = errors(q)
        return np.r_[delta,.24*angular]

    def score(q):
        delta,angular=errors(q)
        return dict(position_mm=round(float(np.linalg.norm(delta)*1000),1),
                    orientation_deg=round(float(np.rad2deg(np.linalg.norm(angular))),2),
                    joint_angles_deg=np.round(np.rad2deg(q),2).tolist())

    measured = score(current)
    commanded = score(snapshot['command'])
    seeds=[('original',snapshot['command']),('measured',current),('midpoint',(lower+upper)*.5)]
    results={}
    for name,seed in seeds:
        fitted = least_squares(residual,np.clip(seed,lower,upper),bounds=(lower,upper),max_nfev=180)
        results[name]=score(fitted.x)
    return dict(time_s=round(p.clock,3),seeded_from_g1_sensors=True,
                current=measured,original_command=commanded,alternative_arm_solutions=results,
                scope='Fixed base, torso, hand orientation target and existing seven arm-joint limits. Static reach diagnostic. A feasible endpoint still needs a collision-free approach and loaded dynamics.')


if __name__ == '__main__':
    folder,output=map(Path,sys.argv[1:])
    result=evaluate(sample(folder))
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(result['time_s'],result['original_command']['position_mm'],[(k,v['position_mm'],v['orientation_deg']) for k,v in result['alternative_arm_solutions'].items()])
