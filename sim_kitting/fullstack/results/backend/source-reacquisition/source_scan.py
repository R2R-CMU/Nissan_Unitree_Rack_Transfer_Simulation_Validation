"""Recover a missing pickup observation by physically aiming the existing wrist camera."""
import json
from pathlib import Path

import cv2
import mujoco
import numpy as np

from sim_kitting.fullstack.compact_cell import cell
from sim_kitting.fullstack.mounted_trial import GuardedMountedTrial
from sim_kitting.fullstack.physics import rz, smooth


class SourceScanTrial(GuardedMountedTrial):
    def __init__(self, *args, image_folder, **kwargs):
        self.image_folder = Path(image_folder)
        self.image_folder.mkdir(parents=True, exist_ok=True)
        self.scan_start = None
        self.scan_origin = None
        self.scan_camera_origin = None
        self.next_exposure = 0.
        self.scan_events = []
        super().__init__(*args, **kwargs)

    def _event(self, event, **detail):
        entry = dict(t=round(float(self.data.time),4), event=event, **detail)
        self.scan_events.append(entry)
        with (self.image_folder / 'observations.jsonl').open('a') as stream:
            stream.write(json.dumps(entry)+'\n')

    def _capture(self, camera, label):
        lens = self.lens
        lens.renderer.update_scene(self.data,camera=camera,scene_option=lens.options)
        rgb = lens.renderer.render().copy()
        lens.renderer.enable_depth_rendering()
        try:
            depth = lens.renderer.render().copy()
        finally:
            lens.renderer.disable_depth_rendering()
        stem=f'{self.order_index+1:02d}-{label}-{camera}'
        cv2.imwrite(str(self.image_folder/(stem+'.png')),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
        cv2.imwrite(str(self.image_folder/(stem+'-depth-mm.png')),
                    np.clip(np.rint(depth*1000),0,65535).astype(np.uint16))

    def _observe_source(self):
        if self.phase != 'walk_to_source':
            return super()._observe_source()
        now=float(self.data.time)
        if self.scan_start is not None and now < self.next_exposure:
            return None
        self.next_exposure=now+.12
        observation=super()._observe_source()
        wrist=self.model.camera('grasp_face_depth').id
        if observation is not None:
            local=np.asarray(observation['xyz'])
            travel=0 if self.scan_camera_origin is None else np.linalg.norm(self.data.cam_xpos[wrist]-self.scan_camera_origin)
            self._event('source observed',camera=observation['sensor'],marker_pixels=int(observation['pixels']),
                        cart_pose_xyz=local.tolist(),estimated_yaw_rad=observation['yaw'],
                        active_search=self.scan_start is not None,
                        wrist_camera_travel_m=round(float(travel),4))
            self._capture(observation['sensor'],'found')
            self.scan_start=None
            return observation
        if self.scan_start is None:
            self.scan_start=now
            self.scan_origin=self._in_map(self.data.site_xpos[self.tool_id]).copy()
            self.scan_camera_origin=self.data.cam_xpos[wrist].copy()
            self._event('ordinary view missing',observed_from=['g1_head_rgb','grasp_face_depth'])
            for cam in ('grasp_face_depth','g1_head_rgb'):
                self._capture(cam,'initial')
        self._event('wrist search exposure',wrist_camera_xyz=self._in_map(self.data.cam_xpos[wrist]).tolist())
        return None

    def _fail(self, reason):
        if reason != 'source_observation_missing' or self.phase != 'walk_to_source' or self.scan_start is None:
            return super()._fail(reason)
        age=float(self.data.time)-self.scan_start
        if age>=4.5:
            self._capture('grasp_face_depth','last-search')
            self._event('search exhausted')
            return super()._fail(reason)
        center=cell('source',self.orders[self.order_index]['source'])+np.array([0.,0.,.045])
        first=center+np.array([-.205,-.081,.078])
        second=center+np.array([-.155,-.025,.060])
        if age < 2.3:
            phase=smooth(np.clip(age/1.25,0,1))
            target=(1-phase)*self.scan_origin+phase*first
        else:
            phase=smooth(np.clip((age-2.3)/1.0,0,1))
            target=(1-phase)*first+phase*second
        # Stop the body at its sensed docking pose. Leg balance and arm joint
        # torques remain active. Only the target frame refers to the rack map.
        self._leg(self.cmd)
        self.target_hand=target
        self.targetq[self.arm_a]=self._ik(self._in_native(target),rz(-self.map_yaw),self.targetq[self.arm_a])
        self.targetq[self.fing_a]=self.closure*self.hand_shut

    def summary(self):
        report=super().summary()
        report['source_view_search']=self.scan_events
        return report
