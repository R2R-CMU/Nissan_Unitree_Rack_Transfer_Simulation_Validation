"""Left arm and thumb fold (DEVELOPMENT, default off: TRIM_LEFT_FOLD=1).

Option A of the self-clearance study. From the start of the run the left arm joints are held at the SONIC HOME left-arm
values (shoulder pitch 0.2, shoulder roll 0.2, shoulder yaw 0, elbow 0.6, wrist 0, 0, 0) and the left thumb is folded
(thumb0 0.0, thumb1 1.047, thumb2 1.745; the other left finger joints stay at 0). Targets are reached on a linear ramp
from the sensed start posture over RAMP_S seconds, and then held for the rest of the run (walk, dock, placement).

Torque law (same form as left_rest.SensedRoll, one term per joint, sensed channels only):
    tau_i = clip(bias_i(q, qd, g_from_accel) + KP*(target_i(t) - q_i) - KD*qd_i, lo_i, hi_i)
Every left arm and left hand actuator is a unit-gain torque motor (checked at construction). Only left arm and left hand
actuators are written; every other entry of the command vector is passed through unchanged.

Config record: the caller writes LEFT_FOLD.json (targets, ramp, gains, start clearance) into the run folder.
"""
import json
import os

import numpy as np

ENV = 'TRIM_LEFT_FOLD'
RECORD = 'left_fold.json'
RAMP_S = 10.0
DT = 0.001                 # one physics step per call (the engine calls cmd once per 1 ms step)
KP = 255.0                 # shoulder and elbow (motion.py table); per-joint gains below
KD = 9.0


def gains_for(name):
    """Per-joint gains, the same table as motion._Arm (hand 10/0.12, wrist 120/2.5, shoulder and elbow 255/9).
    A single 255/9 on the fingers is unstable at the 1 ms step (KD*dt/inertia about 6)."""
    if '_hand_' in name:
        return 10.0, 0.12
    if '_wrist_' in name:
        return 120.0, 2.5
    return KP, KD
HOME_LEFT_ARM = {
    'left_shoulder_pitch_joint': 0.2,
    'left_shoulder_roll_joint': 0.2,
    'left_shoulder_yaw_joint': 0.0,
    'left_elbow_joint': 0.6,
    'left_wrist_roll_joint': 0.0,
    'left_wrist_pitch_joint': 0.0,
    'left_wrist_yaw_joint': 0.0,
}
# TRIM_LEFT_FOLD_THUMB1 (development, default unset = 1.047 as before): thumb_1 fold angle. The 1.047 fold puts the thumb
# 16.6 mm inside the left wrist yaw link at the walk posture (hidden pair, trimstack/self_clear.py on dev/self-clear, 240802e3e);
# 0.62 gives about 6.4 mm over the sampled walk frames. Only thumb_1 changes; scene joint range -0.7243..1.0472.
# Only the fold (TRIM_LEFT_FOLD=1) uses it; with the fold off an invalid value is ignored.
THUMB1_DEFAULT = 1.047
THUMB1_RANGE = (-0.72, 1.0472)


def _thumb1(env=None):
    raw = (os.environ if env is None else env).get('TRIM_LEFT_FOLD_THUMB1')
    if not raw:
        return THUMB1_DEFAULT
    try:
        v = float(raw)
    except ValueError:
        v = None
    if v is None or not (THUMB1_RANGE[0] <= v <= THUMB1_RANGE[1]):
        if os.environ.get('TRIM_LEFT_FOLD') == '1' if env is None else (env.get('TRIM_LEFT_FOLD') == '1'):
            raise ValueError('TRIM_LEFT_FOLD_THUMB1 must be a number in %s' % (THUMB1_RANGE,))
        return THUMB1_DEFAULT
    return v


FOLD_THUMB = {
    'left_hand_thumb_0_joint': 0.0,
    'left_hand_thumb_1_joint': _thumb1(),
    'left_hand_thumb_2_joint': 1.745,
    'left_hand_middle_0_joint': 0.0,
    'left_hand_middle_1_joint': 0.0,
    'left_hand_index_0_joint': 0.0,
    'left_hand_index_1_joint': 0.0,
}
TARGETS = dict(HOME_LEFT_ARM, **FOLD_THUMB)


def fold_on(env=None):
    return (os.environ if env is None else env).get(ENV, '0') == '1'


def check_config(left_rest, env=None):
    """Refuse the fold when the roll hold is on (left_rest is not None): the two holds would stack."""
    if fold_on(env) and left_rest is not None:
        raise ValueError('TRIM_LEFT_FOLD needs the roll hold off (left_rest off): the two holds would stack')


class LeftFold:
    """Held-target controller for the left arm and hand. Same interface as left_rest.SensedRoll: cmd(c, joints43, rates43, accel3)."""

    def __init__(self, m, scratch, targets=None, ramp_s=RAMP_S):
        import mujoco as mj
        self.mj = mj
        self.m, self.s = m, scratch
        self.targets = dict(TARGETS if targets is None else targets)
        self.ramp_s = float(ramp_s)
        if not (np.isfinite(self.ramp_s) and self.ramp_s > 0):
            raise ValueError('ramp must be a positive number of seconds')
        self.joints = []                      # (name, k, dof, act, lo, hi, target)
        for name, tgt in self.targets.items():
            j = m.joint(name)
            k = int(j.qposadr[0]) - 7          # index into the 43-joint sensed order (qpos 7 + k)
            dof = int(j.dofadr[0])
            acts = [a for a in range(m.nu) if m.joint(int(m.actuator_trnid[a, 0])).name == name]
            if len(acts) != 1:
                raise ValueError('expected one actuator for %s' % name)
            a = acts[0]
            unit = (m.actuator_gainprm[a][0] == 1.0 and not m.actuator_biasprm[a][:3].any()
                    and m.actuator_gear[a][0] == 1.0 and m.actuator_trntype[a] == 0)
            if not unit:
                raise ValueError('actuator of %s is not a unit-gain torque motor' % name)
            self.joints.append((name, k, dof, a, float(m.jnt_actfrcrange[j.id][0]), float(m.jnt_actfrcrange[j.id][1]), float(tgt)))
        self.gains = {name: gains_for(name) for name, *_ in self.joints}
        scratch.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT   # the bias needs no contacts
        self.sd = mj.MjData(scratch)
        self.start = None                     # sensed start posture (set at the first call)
        self.n = 0

    def _bias(self, joints43, rates43, accel3):
        s, sd = self.s, self.sd
        sd.qpos[:] = 0.0
        sd.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        sd.qpos[7:50] = np.asarray(joints43, float)
        sd.qvel[:] = 0.0
        sd.qvel[6:49] = np.asarray(rates43, float)
        s.opt.gravity[:] = -np.asarray(accel3, float)     # at rest the accelerometer reads -g
        self.mj.mj_forward(s, sd)
        return np.array(sd.qfrc_bias, float)

    def target_at(self, i, t):
        _, k, _, _, _, _, tgt = self.joints[i]
        f = min(1.0, max(0.0, t / self.ramp_s))
        s0 = self.start[i]
        return s0 + (tgt - s0) * f

    def cmd(self, c, joints43, rates43, accel3):
        j = np.asarray(joints43, float); r = np.asarray(rates43, float)
        if self.start is None:
            self.start = [float(j[k]) for (_, k, _, _, _, _, _) in self.joints]
        out = np.array(c, dtype=float)
        bias = self._bias(j, r, accel3)
        t = self.n * DT
        for i, (name, k, dof, a, lo, hi, tgt) in enumerate(self.joints):
            kp, kd = self.gains[name]
            tau = bias[dof] + kp * (self.target_at(i, t) - j[k]) - kd * r[k]
            out[a] = float(np.clip(tau, lo, hi))
        self.n += 1
        return out


def maybe_fold(m, make_scratch, d, folder=None, targets=None):
    """Option off: returns None and changes nothing. On: builds the controller and writes the config record."""
    if not fold_on():
        return None
    h = LeftFold(m, make_scratch(), targets=targets)
    if folder is not None:
        with open(os.path.join(str(folder), RECORD), 'w') as f:
            json.dump(dict(option=ENV, targets=h.targets, ramp_s=h.ramp_s, gains=h.gains, dt=DT,
                           joints=[dict(name=n, k=k, dof=dof, actuator=a, lo=lo, hi=hi) for (n, k, dof, a, lo, hi, _) in h.joints]),
                      f, indent=1)
    return h
