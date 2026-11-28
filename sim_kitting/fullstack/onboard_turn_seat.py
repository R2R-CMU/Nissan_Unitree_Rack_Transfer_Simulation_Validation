"""Carry forward the measured G1 turn posture while bringing a hatch to its rack."""
import mujoco
import numpy as np

from .free_wrist_turn import rotation_error


class TurnToSeat:
    phases=frozenset(('preinsert','insert','lower','open','withdraw'))

    def __init__(self,turn):
        self.turn=turn
        p=turn.p
        self.previous_ik=p._ik
        self.dof=np.r_[p.arm_d,p.vadr[turn.waist]]
        self.low=np.r_[turn.low[:7],[-.57,-.18,-.36]]
        self.high=np.r_[turn.high[:7],[.57,.18,.36]]
        self.dpos=np.empty((3,p.model.nv))
        self.drot=np.empty_like(self.dpos)
        self.last_waist=None

    def active(self):
        p=self.turn.p
        return p.part_type=='upper_hatch_finisher' and p.phase in self.phases

    def ik(self,xyz,rotation,seed_q=None):
        if not self.active():
            self.last_waist=None
            return self.previous_ik(xyz,rotation,seed_q)
        p=self.turn.p
        m,work=p.model,p.kin
        work.qpos[:]=p.data.qpos
        if self.last_waist is None:
            self.last_waist=p.data.qpos[p.qadr[self.turn.waist]].copy()
        arm=p.data.qpos[p.arm_q] if seed_q is None else seed_q
        prior=np.r_[arm,self.last_waist]
        q=prior.copy()
        for _ in range(25):
            work.qpos[self.turn.indices]=q
            mujoco.mj_kinematics(m,work)
            mujoco.mj_comPos(m,work)
            residual=np.r_[xyz-work.site_xpos[p.tool_id],
                           .40*rotation_error(rotation,work.site_xmat[p.tool_id].reshape(3,3))]
            if np.linalg.norm(residual[:3])<.002 and np.linalg.norm(residual[3:])<.010:
                break
            mujoco.mj_jacSite(m,work,self.dpos,self.drot,p.tool_id)
            jac=np.vstack([self.dpos[:,self.dof],.40*self.drot[:,self.dof]])
            gradient=jac.T@residual
            free=~(((q<self.low+.0002)&(gradient<0))|((q>self.high-.0002)&(gradient>0)))
            jac=jac[:,free]
            increment=np.zeros_like(q)
            increment[free]=np.linalg.solve(jac.T@jac+.002*np.eye(np.sum(free)),jac.T@residual)
            q_next=np.clip(q+np.clip(increment,-.09,.09),self.low,self.high)
            if np.linalg.norm(q_next-q)<1e-4:
                break
            q=q_next
        delta=np.clip(q-prior,-np.r_[np.full(7,.066),np.full(3,.012)],
                            np.r_[np.full(7,.066),np.full(3,.012)])
        self.last_waist=prior[-3:]+delta[-3:]
        return prior[:7]+delta[:7]
