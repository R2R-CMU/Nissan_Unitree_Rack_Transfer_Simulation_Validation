"""Allow the hand to open after the head sees the hatch seated in the commanded pocket."""
from collections import deque

import numpy as np
from .onboard_labels import _face_corners, _faces
from .onboard_rgbd_serial import _surface_pose
from .onboard_vision import OPTICAL_FROM_GL
from .compact_cell import cell
from .compact_job import placement_rotation
from .onboard_recovery import seated_origin_height
from .onboard_release_vision import ReleaseInspection


class HatchSeatCheck:
    def __init__(self, controller):
        self.controller=controller
        self.reader=ReleaseInspection(marked_parts=True)
        self.last_image=None
        self.correction=np.zeros(3)
        self.events=[]
        self.gaps=deque(maxlen=2)
        self.held_arm=None
        self.origin=cell('target',controller.target_slot)
        self.origin[2]+=seated_origin_height('upper_hatch_finisher')
        self.origin[0]+=.036
        self.rotation=placement_rotation('upper_hatch_finisher')
        self.next_phase=controller._goto
        self.arm_move=controller._move_hand
        self.task=controller._run_task_policy
        controller._goto=self.transition
        controller._move_hand=self.move
        controller._run_task_policy=self.update

    def palm_gap(self,frame):
        if frame.depth is None:
            return None
        p=self.controller
        unit=p.orders[p.order_index]['serial']
        first=400+5*(int(unit[-2:])-1)
        corners,ids,_=self.reader.vision.tags.detectMarkers(frame.rgb)
        if ids is None:
            return None
        head=p.data.cam('g1_head_rgb')
        hand=head.xmat.reshape(3,3).T@(p.data.site('grasp_center').xpos-head.xpos)
        gaps=[]
        for n,q in zip(ids.ravel(),corners):
            if not first<=n<first+5:
                continue
            face=_face_corners(_faces(p.part_type)[n-first])
            fit=_surface_pose(q.reshape(4,2),face,frame.intrinsics(),frame.depth)
            if fit is not None:
                _,point=fit
                gaps.append(float(np.linalg.norm(OPTICAL_FROM_GL@point-hand)))
        return float(np.median(gaps)) if gaps else None

    def update(self):
        p=self.controller
        frame=p.camera_frames.get('head')
        if p.phase=='hold_hatch_for_operator':
            p.cmd=np.zeros(3)
            p._leg(p.cmd)
            p.targetq[p.arm_a]=self.held_arm
            p.targetq[p.fing_a]=p.closure*p.hand_shut
            if p.stage_age>=1.5:
                p._fail('hatch_grip_shift_before_insertion')
            return
        if p.part_type=='upper_hatch_finisher' and p.phase=='preinsert' and frame is not None and frame.timestamp!=self.last_image:
            self.last_image=frame.timestamp
            gap=self.palm_gap(frame)
            if gap is not None:
                self.gaps.append((frame.timestamp,gap))
                self.events.append(dict(t=frame.timestamp,phase=p.phase,grip_gap_mm=round(gap*1000,2)))
                if len(self.gaps)==2 and self.gaps[-1][0]-self.gaps[0][0]<=.30 and all(x[1]>.035 for x in self.gaps):
                    self.held_arm=p.data.qpos[p.arm_q].copy()
                    self.next_phase('hold_hatch_for_operator')
                    p.cmd=np.zeros(3)
                    p._leg(p.cmd)
                    p.targetq[p.arm_a]=self.held_arm
                    p.targetq[p.fing_a]=p.closure*p.hand_shut
                    return
        if p.part_type=='upper_hatch_finisher' and p.phase in ('insert','lower') and frame is not None and frame.timestamp!=self.last_image:
            self.last_image=frame.timestamp
            obs=self.reader.measure(frame,p.tags,p.part_type,p.orders[p.order_index]['serial'],self.origin,self.rotation)
            if obs.get('method') and p.phase=='lower' and p.stage_age>.50:
                recent=[r for r in self.reader.history if r['method'] and p.clock-r['time']<=.30]
                if len(recent)>=2:
                    a,b=recent[-2:];e=np.asarray(b['rack_error_m']);delta=np.asarray(a['rack_error_m'])-e
                    if np.linalg.norm(delta)<.025 and b['angle_deg']<=25 and np.linalg.norm(e[:2])<.11:
                        self.correction[:2]=np.clip(self.correction[:2]-np.clip(.20*e[:2],-.009,.009),-.043,.043)
            self.events.append(dict(t=frame.timestamp,phase=p.phase,observation=obs,decision=self.reader.decision(p.clock),correction=self.correction.tolist()))
        return self.task()

    def move(self,goal,duration):
        result=self.arm_move(goal,duration)
        if self.controller.part_type=='upper_hatch_finisher' and self.controller.phase in ('lower','open'):
            return result+self.correction
        return result

    def transition(self,new):
        p=self.controller
        if p.part_type=='upper_hatch_finisher' and p.phase=='lower' and new=='open' and self.reader.decision(p.clock)!='in_position':
            if p.stage_age>=2.50:
                p._fail('hatch_seat_not_confirmed')
            return
        return self.next_phase(new)
