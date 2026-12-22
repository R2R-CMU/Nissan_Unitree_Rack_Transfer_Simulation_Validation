"""DEVELOPMENT, default OFF: hold the left shoulder roll at a start-posture value for the whole run.

Why: the recorded runs start with left shoulder roll 0.38 (clear of the hip). The orient-torso step interpolates the roll
down to the ready value (about 0.12), and at that value the left thumb overlaps the left hip pitch link during the
turn/orient phase and the carry walk (validation/insert_tail_study/SELF_CLEARANCE_NOTES.md). Replay with the roll replaced
by a constant gives: 0.30 -8.3 mm (overlap), 0.35 +11.3 mm, 0.40 +30.7 mm, 0.45 +44.4 mm, 0.50 > 50 mm.

The left shoulder roll actuator is a TORQUE motor (gain 1, bias 0, gear 1, force range +-25 Nm). The option therefore writes
a torque, not an angle:
    tau = qfrc_bias[dof] + KP * (target - q) - KD * qd,   clipped to the force range
with KP = 255 and KD = 9 (the policy's shoulder gains, motion.py), and qfrc_bias = model gravity/Coriolis bias (a model-based
feedforward for this joint; the policy's own feedforward for this joint is not exposed).
Env TRIM_LEFT_REST_ROLL=<rad>, unset = off. From the first tick to the last: the initial roll is set to the target
(no move after the start) and the torque of the roll actuator is replaced at every tick, whatever the phase.
The other actuators and SONIC's choices for them are unchanged.
"""
import json
import math
import os

import numpy as np

LEFT_ROLL_JOINT = 'left_shoulder_roll_joint'
ROLL_MIN_RAD = 0.30      # lower end of the requested range; 0.30 itself OVERLAPS (-8.3 mm)
ROLL_MAX_RAD = 0.50      # upper end of the requested range (clear, > 50 mm)
DEFAULT_ROLL_RAD = 0.40
KP = 255.0               # policy shoulder gains (motion.py)
KD = 9.0
ENV = 'TRIM_LEFT_REST_ROLL'
RECORD = 'left_rest.json'  # written to the run folder only when the option is on


def checked_roll(value):
    """Validate a requested roll (rad). Raises ValueError outside [ROLL_MIN_RAD, ROLL_MAX_RAD] or if not finite."""
    v = float(value)
    if not math.isfinite(v) or not (ROLL_MIN_RAD <= v <= ROLL_MAX_RAD):
        raise ValueError('left shoulder roll must be in [%.2f, %.2f] rad, got %r' % (ROLL_MIN_RAD, ROLL_MAX_RAD, value))
    return v


def from_env(env=None):
    """The target roll from TRIM_LEFT_REST_ROLL, or None when unset/empty (option off)."""
    raw = (os.environ if env is None else env).get(ENV, '').strip()
    if raw == '':
        return None
    return checked_roll(raw)


def torque(q, qd, bias, target, lo, hi, kp=KP, kd=KD):
    """The roll torque law (scalars). Clipped to [lo, hi]."""
    return float(np.clip(bias + kp * (target - q) - kd * qd, lo, hi))


class RollHold:
    """Holds the left shoulder roll at target for model m (actuator and dof looked up by joint name)."""

    def __init__(self, m, target):
        import mujoco as mj
        self.mj = mj
        self.m = m
        self.target = checked_roll(target)
        joint = m.joint(LEFT_ROLL_JOINT)
        self.adr = int(joint.qposadr[0])
        self.dof = int(joint.dofadr[0])
        self.lo, self.hi = float(m.jnt_actfrcrange[joint.id][0]), float(m.jnt_actfrcrange[joint.id][1])
        acts = [a for a in range(m.nu) if m.joint(int(m.actuator_trnid[a, 0])).name == LEFT_ROLL_JOINT]
        if len(acts) != 1:
            raise ValueError('expected one actuator for %s, found %d' % (LEFT_ROLL_JOINT, len(acts)))
        self.act = acts[0]
        unit_motor = (m.actuator_gainprm[self.act][0] == 1.0 and not m.actuator_biasprm[self.act][:3].any()
                      and m.actuator_gear[self.act][0] == 1.0 and m.actuator_trntype[self.act] == 0)
        if not unit_motor:
            raise ValueError('roll actuator is not the expected unit-gain torque motor')

    def start(self, d):
        """Set the initial roll to the target and zero its velocity (call once, after the initial state is set)."""
        d.qpos[self.adr] = self.target
        d.qvel[self.dof] = 0.0
        self.mj.mj_forward(self.m, d)

    def cmd(self, c, d):
        """Command vector with the roll torque replaced (a copy; the input is not modified)."""
        out = np.array(c, dtype=float)
        out[self.act] = torque(d.qpos[self.adr], d.qvel[self.dof], d.qfrc_bias[self.dof], self.target, self.lo, self.hi)
        return out


def maybe_hold(m, d, folder=None, env=None):
    """Option off: returns None and changes nothing. On: applies the start, writes RECORD into folder, returns the hold."""
    target = from_env(env)
    if target is None:
        return None
    h = RollHold(m, target)
    h.start(d)
    if folder is not None:
        with open(os.path.join(str(folder), RECORD), 'w') as f:
            json.dump(dict(option=ENV, target_rad=target, kp=KP, kd=KD, actuator=LEFT_ROLL_JOINT), f, indent=1)
    return h
