"""Fit a loaded upper-pocket approach using the G1 arm and waist joint limits."""
import mujoco
import numpy as np
from sim_kitting.fullstack.free_wrist_turn import rotation_error
from upper_dock import enable_upper_dock


def enable_loaded_reach(p):
    original_arm = p._ik
    enable_upper_dock(p)
    m = p.model
    waist = np.array([m.actuator('waist_'+axis+'_joint').id for axis in ('yaw','roll','pitch')])
    joints = np.r_[p.arm_q,p.qadr[waist]]
    dofs = np.r_[p.arm_d,p.vadr[waist]]
    angular_lo=np.deg2rad([-20.,-8.,-16.])
    angular_hi=np.deg2rad([20.,8.,16.])
    lo=np.r_[p.limits[:,0]+.002,angular_lo]
    hi=np.r_[p.limits[:,1]-.002,angular_hi]
    jac_position=np.zeros((3,m.nv))
    jac_rotation=np.zeros_like(jac_position)
    active_phases={'preinsert','insert','lower','open','withdraw'}

    def solve(target, attitude, seed=None):
        if p.phase not in active_phases:
            p.targetq[waist]+=np.clip(-p.targetq[waist],-.006,.006)
            return original_arm(target,attitude,seed)
        fk=p.kin
        fk.qpos[:]=p.data.qpos
        q0=np.r_[p.data.qpos[p.arm_q] if seed is None else seed,p.targetq[waist]]
        q=np.clip(q0,lo,hi)
        for _ in range(28):
            fk.qpos[joints]=q
            mujoco.mj_kinematics(m,fk)
            mujoco.mj_comPos(m,fk)
            d=target-fk.site_xpos[p.tool_id]
            angle=rotation_error(attitude,fk.site_xmat[p.tool_id].reshape(3,3))
            if np.linalg.norm(d)<.002 and np.linalg.norm(angle)<.025:
                break
            mujoco.mj_jacSite(m,fk,jac_position,jac_rotation,p.tool_id)
            jac=np.vstack((jac_position[:,dofs],.24*jac_rotation[:,dofs]))
            residual=np.r_[d,.24*angle]
            free=np.ones(len(q),dtype=bool)
            dq=np.zeros_like(q)
            for _ in range(4):
                j=jac[:,free]
                dq[:]=0
                dq[free]=j.T@np.linalg.solve(j@j.T+np.eye(6)*.0012,residual)
                blocked=((dq<0)&(q<=lo+.001))|((dq>0)&(q>=hi-.001))
                if not np.any(blocked & free):break
                free &= ~blocked
            q=np.clip(q+np.clip(dq,-.08,.08),lo,hi)
        p.targetq[waist]=q0[-3:]+np.clip(q[-3:]-q0[-3:],-.006,.006)
        return q0[:7]+np.clip(q[:7]-q0[:7],-.045,.045)
    p._ik=solve
