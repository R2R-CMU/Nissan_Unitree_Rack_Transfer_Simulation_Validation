"""Left shoulder roll hold at a start-posture value (DEVELOPMENT, default ON at 0.40 for new development runs).

Background (validation/insert_tail_study/SELF_CLEARANCE_NOTES.md): the recorded start roll is 0.38 and the orient-torso
segment moves it to about 0.12, where the left thumb overlaps the left hip pitch link in the turn and carry walk.

Env TRIM_LEFT_REST_ROLL: unset or a value in [0.30, 0.50] -> ON at that value (unset = 0.40); 'off' -> OFF (recipe runs).
The roll is held from the first tick to the last. The torque law uses SENSED channels only:
  encoders (joints, joint rates), the pelvis accelerometer (gravity direction in the pelvis frame); no base pose, no
  base velocity and no simulator state beyond those channels. The gravity bias comes from the policy's model
  (a scratch copy of the robot model with the base fixed at identity and the gravity vector set from the accelerometer):
      tau = bias(q_sensed, qd_sensed, g_from_accel) + KP*(target - q_sensed) - KD*qd_sensed, clipped to the force range.
KP = 255, KD = 9 (the policy's shoulder gains). The left shoulder roll actuator is a torque motor (gain 1, bias 0).
"""
import json
import math
import os

import numpy as np

LEFT_ROLL_JOINT = 'left_shoulder_roll_joint'
ROLL_K = 16                  # index of the left shoulder roll in the 43-joint order (left arm 15..21)
ROLL_MIN_RAD = 0.30          # 0.30 overlaps (-8.3 mm in the replay); allowed for pilots only
ROLL_MAX_RAD = 0.50
DEFAULT_ROLL_RAD = 0.40
KP = 255.0
KD = 9.0
START_MIN_MM = 5.0           # start check: arm-to-body collision distance at the start posture must be at least this
NEIGHBOUR_MM = 10.0          # neighbour rule (fixed in advance): pairs with a visual distance below this in the neutral pose (qpos0)
ENV = 'TRIM_LEFT_REST_ROLL'
RECORD = 'left_rest.json'
LEFT_ARM_KEYS = ('shoulder', 'elbow', 'wrist', 'hand')


def checked_roll(value):
    v = float(value)
    if not math.isfinite(v) or not (ROLL_MIN_RAD <= v <= ROLL_MAX_RAD):
        raise ValueError('left shoulder roll must be in [%.2f, %.2f] rad, got %r' % (ROLL_MIN_RAD, ROLL_MAX_RAD, value))
    return v


def from_env(env=None):
    """Target roll: None (off) for 'off'; DEFAULT_ROLL_RAD when unset or empty; otherwise the checked value."""
    raw = (os.environ if env is None else env).get(ENV, '').strip()
    if raw == '':
        return DEFAULT_ROLL_RAD
    if raw.lower() == 'off':
        return None
    return checked_roll(raw)


def torque(q, qd, bias, target, lo, hi, kp=KP, kd=KD):
    """Roll torque law from sensed values (scalars), clipped to [lo, hi]."""
    return float(np.clip(bias + kp * (target - q) - kd * qd, lo, hi))


def left_arm_ids(m):
    out = []
    for b in range(m.nbody):
        n = m.body(b).name
        if n.startswith('left_') and any(k in n for k in LEFT_ARM_KEYS):
            out.append(b)
    return out


class SensedRoll:
    """Roll hold for model m. scratch is a second model of the same robot (used only for the gravity bias)."""

    def __init__(self, m, scratch, target):
        import mujoco as mj
        self.mj = mj
        self.m, self.s = m, scratch
        self.target = checked_roll(target)
        joint = m.joint(LEFT_ROLL_JOINT)
        self.adr = int(joint.qposadr[0])                 # qpos index (7 + ROLL_K)
        self.dof = int(joint.dofadr[0])                  # qvel index (6 + ROLL_K)
        self.lo, self.hi = float(m.jnt_actfrcrange[joint.id][0]), float(m.jnt_actfrcrange[joint.id][1])
        acts = [a for a in range(m.nu) if m.joint(int(m.actuator_trnid[a, 0])).name == LEFT_ROLL_JOINT]
        if len(acts) != 1:
            raise ValueError('expected one actuator for %s' % LEFT_ROLL_JOINT)
        self.act = acts[0]
        unit = (m.actuator_gainprm[self.act][0] == 1.0 and not m.actuator_biasprm[self.act][:3].any()
                and m.actuator_gear[self.act][0] == 1.0 and m.actuator_trntype[self.act] == 0)
        if not unit:
            raise ValueError('roll actuator is not the expected unit-gain torque motor')
        scratch.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT   # the bias needs no contacts (the scene has many meshes)
        self.sd = mj.MjData(scratch)
        self.scratch_dof = self.dof

    def bias_sensed(self, joints43, rates43, accel3):
        """Gravity+Coriolis bias on the roll dof from sensed channels only (scratch model, base fixed at identity)."""
        s, sd = self.s, self.sd
        sd.qpos[:] = 0.0
        sd.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        sd.qpos[7:50] = np.asarray(joints43, float)
        sd.qvel[:] = 0.0
        sd.qvel[6:49] = np.asarray(rates43, float)
        g = -np.asarray(accel3, float)                   # at rest the accelerometer reads -g: gravity in the pelvis frame is -accel
        s.opt.gravity[:] = g
        self.mj.mj_forward(s, sd)
        return float(sd.qfrc_bias[self.scratch_dof])

    def cmd(self, c, joints43, rates43, accel3):
        """Command vector with the roll torque replaced by the sensed law (copy; input not modified)."""
        out = np.array(c, dtype=float)
        j = np.asarray(joints43, float); r = np.asarray(rates43, float)
        bias = self.bias_sensed(j, r, accel3)
        out[self.act] = torque(j[ROLL_K], r[ROLL_K], bias, self.target, self.lo, self.hi)
        return out


def start_clearance_mm(m, d, mj):
    """Smallest collision distance (mm) between the left arm and any other body that is not adjacent, at the current state."""
    arm = set(left_arm_ids(m))
    adj = lambda a, b: a == b or m.body_parentid[a] == b or m.body_parentid[b] == a
    best = 1e9
    for g1 in range(m.ngeom):
        b1 = int(m.geom_bodyid[g1])
        if b1 not in arm or not (m.geom_contype[g1] or m.geom_conaffinity[g1]):
            continue
        for g2 in range(m.ngeom):
            b2 = int(m.geom_bodyid[g2])
            if b2 in arm or adj(b1, b2) or not (m.geom_contype[g2] or m.geom_conaffinity[g2]):
                continue
            v = mj.mj_geomDistance(m, d, g1, g2, 0.05, np.zeros(6)) * 1e3
            best = min(best, v)
    return best


def neighbour_pairs(m, d, mj, limit_mm=NEIGHBOUR_MM):
    """Body pairs (left arm vs other bodies) whose VISUAL distance at the neutral pose qpos0 is below limit_mm (fixed rule)."""
    mj.mj_resetData(m, d)
    d.qpos[:] = m.qpos0
    mj.mj_forward(m, d)
    arm = set(left_arm_ids(m))
    out = set()
    for g1 in range(m.ngeom):
        b1 = int(m.geom_bodyid[g1])
        if b1 not in arm or m.geom_contype[g1] or m.geom_conaffinity[g1]:
            continue
        for g2 in range(m.ngeom):
            b2 = int(m.geom_bodyid[g2])
            if b2 in arm or m.geom_contype[g2] or m.geom_conaffinity[g2]:
                continue
            v = mj.mj_geomDistance(m, d, g1, g2, 0.05, np.zeros(6)) * 1e3
            if v < limit_mm:
                out.add((m.body(b1).name, m.body(b2).name))
    return sorted(out)


def maybe_hold(m, make_scratch, d, folder=None, target=None):
    """target None (option off): returns None, changes nothing. Otherwise: start check, sets the start roll, writes RECORD.
    make_scratch is called only when on, so an off run compiles no second model."""
    if target is None:
        return None
    import mujoco as mj
    h = SensedRoll(m, make_scratch(), checked_roll(target))
    d.qpos[h.adr] = target
    d.qvel[h.dof] = 0.0
    mj.mj_forward(m, d)
    clear = start_clearance_mm(m, d, mj)
    if clear < START_MIN_MM:
        raise ValueError('start posture refused: left arm to body %.2f mm < %.1f mm' % (clear, START_MIN_MM))
    if folder is not None:
        with open(os.path.join(str(folder), RECORD), 'w') as f:
            json.dump(dict(option=ENV, left_rest=target, kp=KP, kd=KD, sensed_channels=['joints', 'rates', 'accel_gravity'],
                           start_clearance_mm=round(clear, 2)), f, indent=1)
    return h


# DEVELOPMENT, default off (TRIM_LEFT_REF_HOLD=1): SONIC's reference for the left shoulder roll (job.targetq) is the held roll,
# not the SONIC HOME value (0.2), from the first tick wherever targetq is set (LocoSkill, Approach, navigation's arm ramp).
# The reference is only read by SONIC for the leg conditioning; the roll motor itself is still driven by the hold torque.
REF_ENV = 'TRIM_LEFT_REF_HOLD'


def ref_hold_on(env=None):
    return (os.environ if env is None else env).get(REF_ENV, '0') == '1'


def write_ref_roll(job, model, roll):
    """Set job.targetq for the left shoulder roll actuator to the held roll (no-op when the flag is off or roll is None)."""
    if roll is None or not ref_hold_on():
        return
    job.targetq[int(model.actuator('left_shoulder_roll_joint').id)] = float(roll)

