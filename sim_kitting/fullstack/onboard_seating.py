"""Use the G1 waist to seat long hatch trim, then look into the requested pocket."""
import mujoco
import numpy as np

from .compact_cell import world
from .free_wrist_turn import rotation_error
from .onboard_recovery import InspectionPolicy
from .onboard_seat_vision import rack_optical_pose


class SeatingPolicy(InspectionPolicy):
    seat_phases = frozenset(('preinsert','insert','lower','open','withdraw'))
    posture_families = frozenset(('upper_hatch_finisher',))

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.waist_act = np.array([self.model.actuator('waist_'+n+'_joint').id for n in ('yaw','roll','pitch')])
        self.pose_waist = np.zeros(3)
        self.upper_q = np.r_[self.arm_q,self.qadr[self.waist_act]]
        self.upper_dof = np.r_[self.arm_d,self.vadr[self.waist_act]]
        self.posture_min = np.r_[self.limits[:,0]+.002,[-.45,-.15,-.38]]
        self.posture_max = np.r_[self.limits[:,1]-.002,[.45,.15,.38]]
        self.posture_cost = np.r_[np.full(7,.04),.15,.6,.22]**2
        self.position_jacobian = np.empty((3,self.model.nv))
        self.rotation_jacobian = np.empty((3,self.model.nv))

    def _ik(self,xyz,rotation,seed_q=None):
        if self.phase not in self.seat_phases or self.part_type not in self.posture_families:
            return super()._ik(xyz,rotation,seed_q)
        m,work=self.model,self.kin
        work.qpos[:]=self.data.qpos
        initial=np.r_[self.data.qpos[self.arm_q] if seed_q is None else seed_q,self.pose_waist]
        q=initial.copy()
        for _ in range(48):
            work.qpos[self.upper_q]=q
            mujoco.mj_kinematics(m,work)
            mujoco.mj_comPos(m,work)
            pos=xyz-work.site_xpos[self.tool_id]
            angular=rotation_error(rotation,work.site_xmat[self.tool_id].reshape(3,3))
            if np.linalg.norm(pos)<.0015 and np.linalg.norm(angular)<.022:
                break
            mujoco.mj_jacSite(m,work,self.position_jacobian,self.rotation_jacobian,self.tool_id)
            jac=np.vstack([self.position_jacobian[:,self.upper_dof],.21*self.rotation_jacobian[:,self.upper_dof]])
            residual=np.r_[pos,.21*angular]
            free=np.ones(len(q),dtype=bool)
            # A saturated wrist motion cannot help place the part. Reallocate the
            # correction among the remaining arm and waist joints.
            for _ in range(3):
                active=jac[:,free]
                dq=np.zeros_like(q)
                h=active.T@active+np.diag(.0006+.009*self.posture_cost[free])
                bias=.0002*self.posture_cost[free]*(q[free]-initial[free])
                dq[free]=np.linalg.solve(h,active.T@residual-bias)
                bound=((q<=self.posture_min+.0005)&(dq<0))|((q>=self.posture_max-.0005)&(dq>0))
                if not np.any(bound & free):
                    break
                free &= ~bound
            q=np.clip(q+np.clip(dq,-.10,.10),self.posture_min,self.posture_max)
        self.pose_waist=initial[-3:]+np.clip(q[-3:]-initial[-3:],-.012,.012)
        self.targetq[self.waist_act]=self.pose_waist
        return initial[:7]+np.clip(q[:7]-initial[:7],-.10,.10)

    def _check_lift(self):
        # A panel can pivot on its shelf before clearing the lip. Its center
        # may truly move slightly downward while the fingers lift its edge.
        # Use a bounded straight retraction and verify displacement outside the
        # source pocket before any carry command.
        if self.part_type=='upper_hatch_finisher' and self._bilateral() and self.initial_object is not None:
            pose=self._inspect_held()
            if pose is not None and np.linalg.norm(pose[0]-self.data.site_xpos[self.tool_id])<.085:
                if pose[0][2]-self.initial_object[2]>=.012:
                    self.seen_lift=self.clock
                else:
                    self.deferred_lift=True
                    self.events.append(dict(t=round(self.clock,3),event='verify_pivoting_strip_during_retraction'))
                return True
        return super()._check_lift()

    def _goto(self,phase):
        if self.phase=='lower' and phase=='open':
            reached=self._in_map(self.data.site_xpos[self.tool_id])
            error=reached-(self.place+np.array([0.,0.,.003]))
            if np.linalg.norm(error[:2])>.065 or abs(error[2])>.035:
                if self.stage_age<3.0:
                    return
                self.events.append(dict(t=round(self.clock,3),event='seating_wrist_error',
                                        error_mm=(1000*error).round(1).tolist()))
                self._fail('seating_pose_not_reached')
                return
        super()._goto(phase)

    def _view(self,around,prior):
        if self.phase in ('withdraw','verify_placement') and 'head' in self.camera_frames:
            frame=self.camera_frames['head']
            self.part_exposure=frame.timestamp
            head=self.data.cam('g1_head_rgb')
            # Both the pocket and the workpiece are visible to this same camera.
            # Their relative measurement avoids map-frame drift during a gait step.
            optical=rack_optical_pose(self.vision,frame,self.tags,head.xpos,head.xmat.reshape(3,3))
            if optical is not None:
                pose=self.vision.locate_part(frame,*optical,self.part_type,around,prior,
                                            unit=self.orders[self.order_index].get('serial'))
                if pose is not None:
                    self.fixes['part_measured_from_rack_tags']+=1
                    return pose
            # The time window can bridge an occluded landmark. Mixing in a
            # drifting odometry frame can move a physically stationary trim by
            # several centimetres and invalidate good observations.
            return None
        return super()._view(around,prior)

    def update(self,sample,frames):
        if self.phase=='verify_placement':
            head=self.data.cam('g1_head_rgb')
            x,y,z=head.xmat.reshape(3,3).T@(world('target',self.dest)-head.xpos)
            target=self.pose_waist+[-np.arctan2(x,-z),0.,-np.arctan2(y,-z)]
            if self.stage_age>.8:
                target[0]+=.15*np.sin(2.6*self.stage_age)
            limits=np.array([.58,.14,.40])
            self.pose_waist+=np.clip(np.clip(target,-limits,limits)-self.pose_waist,-.015,.015)
        elif self.phase not in self.seat_phases:
            self.pose_waist-=np.clip(self.pose_waist,-.012,.012)
        self.targetq[self.waist_act]=self.pose_waist
        return super().update(sample,frames)
