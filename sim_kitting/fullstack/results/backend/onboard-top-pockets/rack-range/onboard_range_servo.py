"""Short-range top-pocket stance control from head RGB-D, calibrated G1 FK and surveyed rack markers."""
import numpy as np

from .compact_cell import YAW, cell, local
from .onboard_control import rz
from .onboard_vision import OPTICAL_FROM_GL
from .onboard_wrist_seat import WristSeatInspectionPolicy, WristPairReader, optical_fit


def angle_delta(a, b):
    return np.arctan2(np.sin(a-b), np.cos(a-b))


class RackRangePolicy(WristSeatInspectionPolicy):
    def _measure_stance(self):
        frame=self.camera_frames.get('head')
        if frame is None or frame.depth is None:
            return None
        if not hasattr(self,'dock_reader'):
            self.dock_reader=WristPairReader()
        quads, ids, _ = self.vision.tags.detectMarkers(frame.rgb)
        if ids is None:
            return None
        detections={int(i):q.reshape(4,2) for i,q in zip(ids.flat,quads)}
        fit=optical_fit(detections,self.dock_reader.rack,frame.depth,frame.intrinsics(),(.28,3.))
        if fit is None:
            return None
        rot, t = fit
        eye=self.data.cam('g1_head_rgb')
        pelvis=self.data.body('pelvis')
        world_from_eye=rot.T@OPTICAL_FROM_GL
        world_from_fk=world_from_eye@eye.xmat.reshape(3,3).T
        origin=-rot.T@t+world_from_fk@(pelvis.xpos-eye.xpos)
        attitude=world_from_fk@pelvis.xmat.reshape(3,3)
        yaw=angle_delta(np.arctan2(attitude[1,0],attitude[0,0]),YAW['target'])
        return np.r_[local('target',origin)[:2],yaw]

    def _run_task_policy(self):
        if (self.target_slot//5!=0 or self.part_type!='lh_upper_b_pillar' or
            self.phase not in ('preinsert','insert','lower','open') or 'wrist' not in self.cameras):
            return super()._run_task_policy()
        if not hasattr(self,'range_order') or self.range_order!=self.order_index:
            self.range_order=self.order_index
            self.range_pose=None
            self.range_fix=-np.inf
            self.range_velocity=np.zeros(2)
            self.range_speed=np.zeros(3)
            self.max_insert_x=-np.inf
        fix=self._measure_stance()
        if fix is not None:
            if self.range_pose is not None and self.clock-self.range_fix<.5:
                dt=max(.02,self.clock-self.range_fix)
                self.range_velocity=.65*self.range_velocity+.35*(fix[:2]-self.range_pose[:2])/dt
            self.range_pose=fix
            self.range_fix=self.clock
            self.fixes['head_measured_dock_stance']+=1
            self.nav.last_fix=self.clock
            self.nav.lost=False
            if self.phase=='insert':
                self.max_insert_x=max(self.max_insert_x,fix[0])
                if self.max_insert_x-fix[0]>.14 and self.stage_age>1.0:
                    self._leg(np.zeros(3))
                    self._fail('robot_moved_away_during_insertion')
                    return
        if self.clock-self.range_fix>.60:
            self._leg(np.zeros(3))
            if self.stage_age>1.1:
                self._fail('insertion_rack_not_visible')
            return
        nav_command, leg_command = self.nav.command, self._leg
        def dock_velocity(station, slot, goal_offset_x=0.):
            goal=np.array([.025+goal_offset_x,cell('target',slot)[1]+self.target_dock_lateral])
            err=goal-self.range_pose[:2]
            desired=np.clip(1.55*err,[-.18,-.13],[.20,.13])
            world_cmd=np.clip(desired+.65*(desired-self.range_velocity),[-.24,-.18],[.26,.18])
            heading=self.range_pose[2]
            command=np.r_[rz(-heading)[:2,:2]@world_cmd,np.clip(-1.35*heading,-.24,.24)]
            self.range_speed+=np.clip(command-self.range_speed,[-.025,-.025,-.035],[.025,.025,.035])
            self.nav.at_goal=np.linalg.norm(err)<.043 and abs(heading)<.13
            if fix is not None and self.clock-getattr(self,'last_range_event',-np.inf)>.35:
                self.events.append(dict(t=round(self.clock,3),event='head_rack_stance',
                       phase_name=self.phase,gate_x=round(float(goal[0]),3),
                       estimated_xyz_yaw=np.round(self.range_pose,4).tolist(),
                       rack_velocity=np.round(self.range_velocity,3).tolist(),command=np.round(self.range_speed,3).tolist()))
                self.last_range_event=self.clock
            return self.range_speed.copy()
        def apply_dock_velocity(_):
            # The route planner's integral and optical pose controller are independent.
            # Only one speed command reaches the gait near the pocket.
            self.velocity_integral[:]=0.
            self.cmd=self.range_speed.copy()
            leg_command(self.cmd)
        self.nav.command=dock_velocity
        self._leg=apply_dock_velocity
        try:
            return super()._run_task_policy()
        finally:
            self.nav.command=nav_command
            self._leg=leg_command
