"""Leg odometry stance rule for the walk skill (DEVELOPMENT option, default off: TRIM_LEG_ODOMETRY=1).

The baseline (LocoSkill._odometry) anchors the pelvis position to one ankle. It switches anchor only when the other
ankle is more than 1 cm lower, and at every switch it does not carry the pelvis motion of that block. Replays of
recorded walks (sensed inputs only) showed two faults, both with the same numbers on three walks:

1. Wrong stance foot. The swing foot is about 9 mm higher than the stance foot during a sideways walk, so the 1 cm
   margin is never reached and the anchor stays on the swinging foot. The lowest-ankle rule picked the foot that was
   planted in 230 of 232 single-planted blocks (the baseline: 159 of 232). The error is the swing foot's motion.
2. Lost motion at a switch. The block of a switch keeps the previous position, so one block of pelvis motion
   (about 5 mm at 0.28 m/s) is dropped at each switch. The dropped motion summed to about 0.04 m on one walk.

This module applies the lowest-ankle rule with no margin, and at a switch first evaluates the position on the old
anchor for the current block. It uses only the joint encoders and the attitude integrated from the gyro (the same
inputs as _odometry). No parameter is fitted. Enable it with TRIM_LEG_ODOMETRY=1.

Scope: MissionSkill._odometry, so the carry walk (CarryStepSkill) is included, and with TRIM_DEST_ODO=1 the rule runs
on every 1 ms tick (_dest_odometry), not per 20 ms block. Known risk: with no margin, noise on the ankle heights
makes the stance switch often, and each switch adds the foot-to-foot measurement error to the anchor. A 1 mm rms
ankle noise gave about 20 mm rms drift over 10 s in a synthetic check (baseline 1.5 mm). The recorded runs have no
encoder noise, so this does not affect them; it must be revisited before any use with noisy encoders.
"""
import os

import numpy as np

ENV = 'TRIM_LEG_ODOMETRY'


def enabled():
    return os.environ.get(ENV, '0') == '1'


def update(skill, joints):
    """Advance skill.p, skill.anchor, skill.stance and skill.height for one control block.

    skill must provide _feet_relative(joints) -> (feet (2, 3) with the pelvis at the origin, height), and the
    attributes p, anchor, stance, data (qpos buffer). Same outputs as LocoSkill._odometry.
    """
    feet, skill.height = skill._feet_relative(joints)
    s = int(np.argmin(feet[:, 2]))
    if skill.anchor is not None and s == skill.stance:
        skill.p = skill.anchor - feet[s, :2]
    else:
        if skill.anchor is not None and skill.stance is not None:
            # A switch: the block's motion is taken on the old foot before the new anchor is set.
            skill.p = skill.anchor - feet[skill.stance, :2]
        skill.anchor = skill.p + feet[s, :2]
        skill.stance = s
    skill.data.qpos[:2] = skill.p
    skill.data.qpos[2] = skill.height
