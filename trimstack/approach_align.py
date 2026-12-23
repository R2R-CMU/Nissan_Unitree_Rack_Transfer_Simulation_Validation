"""Align a settled S13 observation stance without commanding a base transform.

This module solves both leg chains on the controller's kinematic model. Only
joint torques ever leave the policy. The feet should stay planted during the
upper-body transition. The final pose is reacquired, never assumed.
"""
import numpy as np
import mujoco as mj
from .approach import Approach
from .motion import Unreachable, _rvec


def _plan(arm,start,goal):
    """Preserve foot poses at each interpolation sample with damped leg IK."""
    m,d=arm.m,arm.d
    d.qpos[:]=start
    mj.mj_kinematics(m,d)
    feet=d.xpos[arm.feet].copy()
    rot=d.xmat[arm.feet].reshape(2,3,3).copy()
    path=np.linspace(start,goal,45)
    if arm.left_roll is not None:
        # Posture-aware: the held roll is the target throughout (no elbow-swing abduction).
        goal=np.array(goal,float); goal[23]=arm.left_roll
        path=np.linspace(start,goal,45); path[:,23]=arm.left_roll
    else:
        path[:,23]=np.interp(np.linspace(0,1,len(path)),[0.,.30,.7,1.],
                             [start[23],max(.45,goal[23]),max(.45,goal[23]),goal[23]])
    path[:,3:7]/=np.linalg.norm(path[:,3:7],axis=1)[:,None]
    leg=path[0,7:19].copy()
    low,high=m.jnt_range[1:13].T
    for q in path[1:]:
        d.qpos[:]=q
        for _ in range(15):
            d.qpos[7:19]=leg
            mj.mj_kinematics(m,d)
            mj.mj_comPos(m,d)
            largest=0.
            for idx,b in enumerate(arm.feet):
                dp=feet[idx]-d.xpos[b]
                dw=_rvec(rot[idx]@d.xmat[b].reshape(3,3).T)
                if np.linalg.norm(dp)<.00008 and np.linalg.norm(dw)<.00045:
                    continue
                J=arm.J
                mj.mj_jacBody(m,d,J[:3],J[3:],b)
                Q=J[:,6+6*idx:12+6*idx].copy()
                Q[3:]*=.2
                step=Q.T@np.linalg.solve(Q@Q.T+2e-6*np.eye(6),np.r_[dp,.2*dw])
                step=np.clip(step,-.045,.045)
                leg[6*idx:6*idx+6]+=step
                largest=max(largest,np.max(abs(step)))
            if largest==0.:
                break
            if np.any(leg<low+.006) or np.any(leg>high-.006):
                raise Unreachable('leg limit')
        else:
            raise Unreachable('feet would move')
        q[7:19]=leg
    return path


class AlignedApproach(Approach):
    brake_lead=.065

    def _begin_transition(self):
        q=self._estimated_pose()
        if np.max(abs(q[:2]-self.goal[:2]))>.09:
            self.reason='Outside verified standing correction envelope'
            return
        rot=np.empty(9)
        mj.mju_quat2Mat(rot,q[3:7])
        if abs(np.arctan2(rot[3],rot[0]))>.16:
            self.reason='Heading too far from rack'
            return
        goal=self.goal.copy()
        reason=''
        for fraction in [1.,.75,.5,.25]:
            goal[:2]=q[:2]+fraction*(self.goal[:2]-q[:2])
            for z in [.779,.772,.764,.754]:
                goal[2]=min(q[2],z)
                try:
                    path=_plan(self.arm,q,goal)
                    self.bank=self.arm.bank(path)
                except Unreachable as exc:
                    reason=str(exc)
                    continue
                self.nom=path[-1].copy()
                self.ramp=self.t
                self.stage='Align torso and raise arm for observation'
                self.info.update(correction_fraction=fraction,planned_height_m=float(goal[2]))
                return
        self.reason='No reachable standing correction: '+reason

