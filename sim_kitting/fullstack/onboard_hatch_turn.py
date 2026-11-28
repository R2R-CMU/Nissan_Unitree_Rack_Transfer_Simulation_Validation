"""Plan a hatch turn with the right arm and waist in the G1's free workspace."""
import mujoco
import numpy as np

from .free_wrist_turn import rotation_error
from .physics import rz,smooth


class HatchTurn:
    def __init__(self,policy):
        self.p=policy
        m=policy.model
        self.waist=np.array([m.actuator('waist_'+n+'_joint').id for n in ('yaw','roll','pitch')])
        self.indices=np.r_[policy.arm_q,policy.qadr[self.waist]]
        self.low=np.r_[policy.limits[:,0]+.012,[-.52,-.15,-.25]]
        self.high=np.r_[policy.limits[:,1]-.012,[.52,.15,.25]]
        geom=lambda names: [i for i,body in enumerate(m.geom_bodyid)
                            if m.geom_contype[i] and m.body(int(body)).name.startswith(names)]
        hand=geom(('right_hand_','right_wrist_','right_elbow_'))
        trunk=geom(('torso_link','pelvis','left_hand_','left_wrist_','left_elbow_'))
        self.pairs=np.array([(a,b) for a in hand for b in trunk],dtype=int)
        self.radius=m.geom_rbound[self.pairs[:,0]]+m.geom_rbound[self.pairs[:,1]]
        self.waist_start=None
        self.waist_target=np.zeros(3)
        self.returning=None
        self.seating=None
        self.nominal_plan=policy._plan_payload_turn
        self.nominal_update=policy.update

    def _clearance(self,q0,q1):
        p=self.p
        closest=.035
        for t in (.0,.25,.5,.75,1.):
            p.kin.qpos[self.indices]=(1-t)*q0+t*q1
            mujoco.mj_kinematics(p.model,p.kin)
            dist=np.linalg.norm(p.kin.geom_xpos[self.pairs[:,0]]-p.kin.geom_xpos[self.pairs[:,1]],axis=1)
            for a,b in self.pairs[dist<self.radius+.035]:
                closest=min(closest,mujoco.mj_geomDistance(p.model,p.kin,int(a),int(b),.035,None))
        return closest

    def plan(self):
        self.nominal_plan()
        p=self.p
        self.waist_start=None
        if p.part_type!='upper_hatch_finisher':
            return
        m,kin=p.model,p.kin
        kin.qpos[:]=p.data.qpos
        origin=p.data.body('pelvis').xpos.copy()
        pelvis=p.data.body('pelvis').xmat.reshape(3,3).copy()
        start=p.data.qpos[self.indices].copy()
        actual_goal=rz(-p.map_yaw)@p.turn_end
        default=np.r_[p.turn_j1,start[-3:]]
        anchor=np.array([.25,-.17,.20])
        lower=np.array([.14,-.32,.10])
        upper=np.array([.36,-.075,.32])

        def measure(q):
            kin.qpos[self.indices]=q
            mujoco.mj_kinematics(m,kin)
            point=pelvis.T@(kin.site_xpos[p.tool_id]-origin)
            error=rotation_error(actual_goal,kin.site_xmat[p.tool_id].reshape(3,3))
            return point,error

        def objective(q):
            point,error=measure(q)
            outside=point-np.clip(point,lower,upper)
            return np.r_[error,5.*outside,.35*(point-anchor),.012*(q-start),
                         .035*q[-3:]]

        _,old_error=measure(default)
        original_angle=np.linalg.norm(old_error)
        if original_angle<np.deg2rad(7):
            return
        best_score=float('inf')
        best=None
        min_clear=min(.009,self._clearance(start,default))
        seeds=(default,start,np.r_[p.stowed_arm,[.30,0.,0.]],
               np.r_[np.array([-.7,-.55,-.35,.20,-.8,.30,-.8]),[-.30,0.,0.]])
        for seed in seeds:
            q=np.clip(seed,self.low+.001,self.high-.001)
            for _ in range(75):
                residual=objective(q)
                jac=np.stack([(objective(q+delta)-residual)/1e-5 for delta in 1e-5*np.eye(len(q))],axis=1)
                grad=jac.T@residual
                free=~(((q<=self.low+1e-5)&(grad>0))|((q>=self.high-1e-5)&(grad<0)))
                active=jac[:,free]
                step=np.zeros_like(q)
                step[free]=np.linalg.solve(active.T@active+.003*np.eye(np.sum(free)),-active.T@residual)
                step=np.clip(step,-.16,.16)
                for scale in (1.,.5,.25,.125):
                    next_q=np.clip(q+scale*step,self.low,self.high)
                    if np.linalg.norm(objective(next_q))<np.linalg.norm(residual)-1e-7:
                        break
                else:
                    break
                q=next_q
            point,error=measure(q)
            angle=np.linalg.norm(error)
            if angle>original_angle-.05 or np.linalg.norm(point-np.clip(point,lower,upper))>.015:
                continue
            clearance=self._clearance(start,q)
            if clearance<min_clear-1e-6:
                continue
            score=angle+.13*np.linalg.norm(point-anchor)+.012*np.linalg.norm(q-start)+.05*np.linalg.norm(q[-3:])
            if score<best_score:
                best_score=score
                best=(q.copy(),angle,point.copy(),clearance)
        if best is None:
            p.events.append(dict(t=round(p.clock,3),event='no_clearer_hatch_turn',
                                 initial_error_deg=round(np.rad2deg(original_angle),2)))
            return
        q,angle,point,clearance=best
        p.turn_j1=q[:7]
        self.waist_start=start[-3:].copy()
        self.waist_target=q[-3:].copy()
        p.events.append(dict(t=round(p.clock,3),event='waist_assisted_hatch_turn',
                             initial_error_deg=round(np.rad2deg(original_angle),2),
                             predicted_error_deg=round(np.rad2deg(angle),2),
                             waist_deg=np.rad2deg(self.waist_target).round(1).tolist(),
                             palm_in_pelvis_m=point.round(3).tolist(),sampled_clearance_m=round(clearance,4)))

    def update(self,sample,frames):
        p=self.p
        output=self.nominal_update(sample,frames)
        if p.phase=='orient_payload' and self.waist_start is not None:
            u=smooth(np.clip(p.stage_age/2.4,0.,1.))
            target=(1-u)*self.waist_start+u*self.waist_target
            self.returning=target.copy()
        elif self.seating is not None and self.seating.active():
            target=self.seating.last_waist
            if target is None:
                target=p.data.qpos[p.qadr[self.waist]].copy()
            self.returning=target.copy()
        elif self.returning is not None:
            self.returning-=np.clip(self.returning,-.008,.008)
            target=self.returning.copy()
            if np.max(np.abs(target))<1e-6:
                self.returning=None
        else:
            return output
        output[self.waist]+=target-p.targetq[self.waist]
        p.targetq[self.waist]=target
        return output


def enable_hatch_turn(policy,through_insertion=False):
    turn=HatchTurn(policy)
    if through_insertion:
        from .onboard_turn_seat import TurnToSeat
        turn.seating=TurnToSeat(turn)
        policy._ik=turn.seating.ik
    policy._plan_payload_turn=turn.plan
    policy.update=turn.update
