"""Carry-only trial. Predict an occluded part from the last image and wrist encoders."""
from collections import deque
import numpy as np
import mujoco
from source_scan import SourceScanTrial


class TactileBridgeTrial(SourceScanTrial):
    MAX_OCCLUSION = 1.50

    def __init__(self, *args, **kwargs):
        self.optical_anchor = None
        self.opposed = deque(maxlen=6)
        self.next_held_frame = 0.
        self.bridge_used = False
        self.bridge_log = []
        self.last_hold_log = -1.
        self.link_digits = {}
        super().__init__(*args, **kwargs)
        for g in range(self.model.ngeom):
            name = self.model.body(self.model.geom_bodyid[g]).name
            if name.startswith('right_hand_'):
                finger = name.split('_')[2]
                if finger in ('thumb','index','middle'):
                    self.link_digits[g] = finger

    def _digit_forces(self):
        # Range of a distributed digit pressure cover. The external contact is
        # anonymous; a mounted sensor cannot query the identity of its neighbour.
        d = self.data
        result = dict(thumb=0.,index=0.,middle=0.)
        for i,c in enumerate(d.contact):
            a,b = map(int,c.geom)
            if (a in self.link_digits) == (b in self.link_digits):
                continue
            digit = self.link_digits[a if a in self.link_digits else b]
            force = np.zeros(6)
            mujoco.mj_contactForce(self.model,d,i,force)
            result[digit] += max(float(force[0]),0.)
        return result

    def _remember(self,pose):
        if pose is None or self.closure < .76:
            return None
        wrist = self.data.site('grasp_center')
        rotation = wrist.xmat.reshape(3,3)
        relative = rotation.T @ (pose[0] - wrist.xpos)
        if np.linalg.norm(relative) > .110:
            return None
        self.optical_anchor = (float(self.data.time),relative,rotation.T@pose[1])
        return pose

    def _read(self,name,around,prior):
        pose = super()._read(name,around,prior)
        if getattr(self,'phase',None) in ('close','lift','extract','carry','orient_payload'):
            self._remember(pose)
        return pose

    def _optics(self):
        # Use the last measured offset to aim the *real* cameras when the wrist
        # no longer points directly at the printed pickup marks.
        if self.optical_anchor is not None:
            t,point,axes = self.optical_anchor
            wrist = self.data.site('grasp_center')
            rotation = wrist.xmat.reshape(3,3)
            for camera in ('grasp_face_depth','g1_head_rgb'):
                pose = self._read(camera,wrist.xpos+rotation@point,rotation@axes)
                if self._remember(pose) is not None:
                    return pose
        return self._remember(super()._inspect_held())

    def _policy(self):
        if self.phase in ('extract','carry','orient_payload'):
            forces = self._digit_forces()
            self.opposed.append(forces['thumb']>.20 and max(forces['index'],forces['middle'])>.20)
            if self.data.time >= self.next_held_frame:
                self._optics()
                self.next_held_frame = self.data.time + .22
        else:
            self.opposed.clear()
        return super()._policy()

    def _inspect_held(self):
        pose = self._optics()
        if pose is not None:
            return pose
        if self.phase != 'carry':
            return None
        now = float(self.data.time)
        got = self.optical_anchor
        age = None if got is None else now-got[0]
        allowed = (not self.bridge_used and self.proved and got is not None and
                   age <= self.MAX_OCCLUSION and len(self.opposed)==self.opposed.maxlen
                   and all(self.opposed) and self.closure>.90)
        if allowed or now - self.last_hold_log > .4:
            self.last_hold_log = now
            self.bridge_log.append(dict(t=round(now,3),mode='carry',used=bool(allowed),
                                        anchor_age_s=None if age is None else round(age,3),
                                        opposed_ticks=sum(self.opposed)))
        if not allowed:
            return None
        self.bridge_used = True
        wrist = self.data.site('grasp_center')
        rotation = wrist.xmat.reshape(3,3)
        return (wrist.xpos+rotation@got[1], rotation@got[2])

    def _goto(self,phase):
        # Every release, including a B-pillar release, needs a newly rendered
        # observation in place and angle. The bridge cannot authorize it.
        if phase=='open' and self.phase=='lower':
            observed=self._optics()
            if not observed:
                return self._handoff('release_not_visible_in_mounted_cameras')
            from sim_kitting.fullstack.physics import rz
            residual=self.place_rotation.T@rz(self.map_yaw)@observed[1]
            deg=float(np.rad2deg(np.arccos(np.clip((np.trace(residual)-1)*.5,-1,1))))
            error=self._in_map(observed[0])-self.dest
            if deg>15. or np.any(np.abs(error)>[.035,.023,.030]):
                return self._handoff('observed_release_outside_pose_limits')
        return super()._goto(phase)

    def summary(self):
        info=super().summary()
        info['hold_bridge'] = dict(used=self.bridge_used,maximum_age_s=self.MAX_OCCLUSION,
                                    events=self.bridge_log,release_requires_current_mounted_rgbd=True)
        return info
