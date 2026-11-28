"""Increase opposition on the Dex3 when turning the long back-door trim."""
import numpy as np


def enable_backdoor_grip(policy):
    original=policy.update
    fingers=policy.fing_a
    limits=policy.model.jnt_range[policy.model.actuator_trnid[fingers,0]]
    joint_names=[policy.model.actuator(int(i)).name for i in fingers]
    # The upper trim places the load on thumb and middle finger. Directly
    # forcing the index to close pushes its tip across the edge of the flange.
    change={'thumb_1':-.30,'thumb_2':-.10,'middle_0':.12,'middle_1':.10}
    bias=np.array([change.get(n.removeprefix('right_hand_').removesuffix('_joint'),0.) for n in joint_names])
    start=None
    saved_gains=None

    def update(sample,frames):
        nonlocal start,saved_gains
        if saved_gains is not None:
            policy.kp[fingers],policy.kd[fingers]=saved_gains
            saved_gains=None
        output=original(sample,frames)
        if policy.part_type!='back_door_finisher' or policy.phase not in (
                'orient_payload','preinsert','insert','lower','open'):
            start=None
            return output
        if start is None:
            if policy.phase!='orient_payload':
                return output
            start=sample.time
        u=float(np.clip((sample.time-start)/.50,0,1))
        strength=u*u*(3.-2.*u)*policy.closure
        output[fingers]=np.clip(output[fingers]+strength*bias,*limits.T)
        saved_gains=policy.kp[fingers].copy(),policy.kd[fingers].copy()
        policy.kp[fingers]*=1.+.8*strength
        policy.kd[fingers]*=np.sqrt(1.+.8*strength)
        return output

    policy.update=update
