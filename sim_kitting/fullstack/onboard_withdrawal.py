"""Confirm the held item during the visible portion of rack withdrawal."""

import numpy as np


class WithdrawalInspection:
    def __init__(self):
        self.latest_exposure = -np.inf
        self.reference = None
        self.first_seen = None
        self.confirmed_at = None
        self.finger_positions = None

    def observe(self, policy):
        frame = policy.camera_frames.get("head")
        if frame is None or frame.timestamp <= self.latest_exposure:
            return
        self.latest_exposure = frame.timestamp
        pose = policy._inspect_held()
        if pose is None or not policy._is_extracted(pose):
            return
        hand = policy.data.site("grasp_center")
        wrist = hand.xmat.reshape(3, 3)
        position = wrist.T @ (pose[0] - hand.xpos)
        rotation = wrist.T @ pose[1]
        if np.linalg.norm(position) > 0.065:
            return
        if self.reference is not None:
            old_position, old_rotation = self.reference
            angle = np.arccos(np.clip((np.trace(old_rotation.T @ rotation) - 1) / 2, -1, 1))
            if np.linalg.norm(old_position - position) > 0.016 or angle > np.deg2rad(16):
                self.first_seen = None
                self.confirmed_at = None
        if self.first_seen is None:
            self.first_seen = frame.timestamp
        elif frame.timestamp - self.first_seen >= 0.08:
            self.confirmed_at = frame.timestamp
            self.finger_positions = policy.data.qpos[policy.qadr[policy.fing_a]].copy()
        self.reference = position, rotation

    def still_held(self, policy):
        if self.confirmed_at is None or policy.clock - self.confirmed_at > 1.25:
            return False
        finger_positions = policy.data.qpos[policy.qadr[policy.fing_a]]
        return (
            policy.closure >= 0.80
            and policy._bilateral()
            and np.max(np.abs(finger_positions - self.finger_positions)) <= 0.11
        )
