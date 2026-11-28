"""Veto an unsupported high release using the surveyed receiver, head image and hand encoders."""
from collections import deque

import numpy as np

from .compact_cell import YAW, cell, local
from .compact_job import placement_rotation
from .onboard_top_empty import depth_survey
from .physics import rz


class TopHatchOpenGate:
    def __init__(self, policy):
        self.policy = policy
        self.update_original = policy.update
        self.run_original = policy._run_task_policy
        self.goto_original = policy._goto
        self.frame = None
        self.last = -np.inf
        self.wait_start = None
        self.samples = deque(maxlen=3)
        self.notes = []

    def update(self, sample, frames):
        self.frame = frames.get('head')
        return self.update_original(sample, frames)

    def run(self):
        p = self.policy
        if p.phase == 'lower' and p.target_slot < 5 and p.part_type == 'upper_hatch_finisher':
            if self.frame is not None and self.frame.timestamp > self.last:
                self.last = self.frame.timestamp
                self.observe(self.frame)
        else:
            self.samples.clear()
            self.wait_start = None
        return self.run_original()

    def observe(self, frame):
        p = self.policy
        desired = cell('target',p.target_slot).copy()
        desired[0] += .036
        desired[2] += .019
        survey = depth_survey(frame,p.tags,p.vision.tags)
        if survey is None or p.pose_anchor is None or p.finger_reference is None:
            self.samples.clear()
            return
        eye = p.data.cam('g1_head_rgb')
        palm = p.data.site('grasp_center')
        camera_R = eye.xmat.reshape(3,3)
        palm_R = palm.xmat.reshape(3,3)
        camera_palm = camera_R.T @ (palm.xpos-eye.xpos)
        palm_world = survey[0] + survey[1] @ camera_palm
        wrist_world_R = survey[1] @ camera_R.T @ palm_R
        part_world = palm_world + wrist_world_R @ p.pose_anchor[0]
        residual = local('target',part_world) - desired
        palm_high = palm_world[2] - desired[2]
        goal_R = rz(YAW['target']) @ placement_rotation(p.part_type)
        angle = np.rad2deg(np.arccos(np.clip((np.trace(goal_R.T @ wrist_world_R @ p.pose_anchor[1])-1)/2,-1,1)))
        fingers = p.data.qpos[p.qadr[p.fing_a]]
        changed = np.max(np.abs(fingers-p.finger_reference))
        age = p.clock-p.last_loaded_image
        # A consistently elevated palm and inferred load can veto opening even
        # if the grasp has slipped. A small height alone cannot certify a seat.
        too_high = palm_high > .035 and residual[2] > .035
        near = (-.010 <= residual[2] <= .015 and abs(residual[0]) <= .025
                and abs(residual[1]) <= .025 and angle <= 15 and age <= 10.
                and changed <= .16 and p._bilateral())
        reading = dict(t=round(p.clock,3),palm_z_mm=round(1000*palm_high,1),
                       trim_xyz_mm=np.round(1000*residual,1).tolist(),angle_deg=round(float(angle),2),
                       grip_image_age_s=round(age,3),finger_change_rad=round(float(changed),3),
                       too_high=bool(too_high),near=bool(near))
        self.notes.append(reading)
        self.samples.append(reading)

    def goto(self, phase):
        p = self.policy
        if phase != 'open' or p.phase != 'lower' or p.target_slot>=5 or p.part_type!='upper_hatch_finisher':
            return self.goto_original(phase)
        if self.wait_start is None:
            self.wait_start = p.clock
        fresh = (len(self.samples) == 3 and p.clock-self.samples[-1]['t'] <= .16
                 and self.samples[-1]['t']-self.samples[0]['t'] <= .42)
        if fresh and all(s['too_high'] for s in self.samples):
            p.events.append(dict(t=round(p.clock,3),event='grip_held_above_receiver'))
            return p._fail('release_held_above_receiver')
        if fresh and all(s['near'] for s in self.samples):
            p.events.append(dict(t=round(p.clock,3),event='near_seat_kinematics_release_permitted'))
            return self.goto_original(phase)
        if p.clock-self.wait_start >= .90:
            p.events.append(dict(t=round(p.clock,3),event='grip_held_uncertain_receiver_clearance'))
            return p._fail('release_held_uncertain_clearance')
        # Keep the grip closed and continue the existing lower/hold command
        # while the next camera exposure resolves the ambiguous measurement.


def enable_hatch_open_gate(policy):
    gate=TopHatchOpenGate(policy)
    policy.update=gate.update
    policy._run_task_policy=gate.run
    policy._goto=gate.goto
    return gate
