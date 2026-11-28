"""Recover a trim that the head camera can identify resting back in its source bay."""
from collections import deque

import numpy as np

from .compact_cell import cell, local, world
from .nissan_parts import NISSAN_PARTS
from .onboard_door_guide import DoorInspectionPolicy
from .onboard_release_vision import depth_survey
from .onboard_rgbd_serial import DepthSerialReader
from .onboard_withdrawal import WithdrawalInspection
from .physics import smooth


class ShelfRetryPolicy(DoorInspectionPolicy):
    def _select(self):
        super()._select()
        self.shelf_reader = DepthSerialReader()
        self.shelf_seen = deque(maxlen=4)
        self.shelf_retries = 0

    def _read_source_bay(self):
        frame = self.camera_frames.get('head')
        if frame is None or self.shelf_retries or self.stage_age < .4:
            return None
        survey = depth_survey(frame, self.tags, self.vision.tags)
        if survey is None:
            return None
        family = self.part_type
        nominal = cell('source',self.source_slot)
        nominal[2] += NISSAN_PARTS[family]['half'][2]
        unit = self.orders[self.order_index].get('serial')
        for offset in (0., -.080, -.135):
            center = world('source', nominal + [offset,0,0])
            pose = self.shelf_reader.locate(frame, *survey, family, unit, center, np.eye(3))
            if pose is None:
                continue
            xyz, attitude = pose
            relative = local('source',xyz) - nominal
            wrist = self.data.site('grasp_center').xpos
            if (not -.17 <= relative[0] <= .055 or abs(relative[1])>.08 or abs(relative[2])>.018
                    or attitude[2,2] < .85 or np.linalg.norm(wrist-xyz)<.145):
                return None
            self.shelf_seen.append((frame.timestamp,xyz.copy(),attitude.copy()))
            if len(self.shelf_seen)<3:
                return None
            times = [o[0] for o in self.shelf_seen]
            if times[-1]-times[0]>.65 or times[-1]-times[0]<.18:
                return None
            if max(np.linalg.norm(a[1]-xyz) for a in self.shelf_seen)>.018:
                return None
            return xyz.copy(),attitude.copy()
        return None

    def _run_task_policy(self):
        if self.phase=='source_regrasp_open':
            self.cmd=self.nav.command('source',self.source_slot,goal_offset_x=-.295)
            self._read_navigation_pose()
            self._leg(self.cmd)
            self.closure = 1-smooth(min(1.,self.stage_age/.55))
            self.targetq[self.fing_a]=self.closure*self.hand_shut
            # Hold the clear arm pose until the fingers finish opening.
            if self.stage_age>=.7:
                self.pose_anchor=None
                self.deferred_lift=False
                self.last_loaded_image=-np.inf
                self.pending_optics.clear()
                self.withdrawal=WithdrawalInspection()
                self.initial_object,self.measured_pick_rotation=self.shelf_pick
                self.retries=max(self.retries,1)
                self._goto('reach_pre')
            return
        if self.phase=='inspect_load' and self.part_type=='back_door_finisher':
            pose=self._read_source_bay()
            if pose is not None:
                self.shelf_pick=pose
                self.shelf_retries+=1
                self.events.append(dict(t=round(self.clock,3),event='requested_serial_observed_resting_in_source_bay',
                                        views=len(self.shelf_seen)))
                self._goto('source_regrasp_open')
                return
        super()._run_task_policy()
