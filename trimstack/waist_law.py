"""Differential waist law (TRIM_WAIST_LAW=diff; default off = bit-identical to the fixed pick feedforward).

Waist roll and pitch are held by the carry's posture law, cmd = ff + kp (tgt - q) - kd qd, with ff fixed at pick time. The
gravity torque of the upper body changes with the lean, so a fixed ff leaves a sag (about 8 mrad in the run r2 record).
With the law on, the feedforward of waist roll and pitch changes by the change of the NOMINAL gravity torque since the first tick:

    ff(t) = ff_pick + [ G(joints now, IMU attitude, held part at its nominal mass and place) - G(same at the first tick) ]

G is computed here from the own model and the measured joints and attitude only. It never reads the simulator's data
(qfrc_bias of the simulation is not used, and nothing from the simulation is passed in).
Waist yaw is commanded motion and is not part of the output.
"""
import os
import numpy as np
import mujoco as mj

MODES = ('off', 'diff')
OUT_JOINTS = ('waist_roll_joint', 'waist_pitch_joint')
ALL_WAIST = ('waist_yaw_joint',) + OUT_JOINTS


def mode(env=None):
    """'off' (default) or 'diff'. Any other value is refused by name."""
    env = os.environ if env is None else env
    value = env.get('TRIM_WAIST_LAW', 'off')
    if value not in MODES:
        raise ValueError('TRIM_WAIST_LAW must be off (default) or diff (got %r)' % (value,))
    return value


def nominal_gravity(model, joints43, imu_quat, part_kg, part_com, wrist_body, data=None):
    """Gravity torque needed on the three waist joints (yaw, roll, pitch) for the posture, own model only.
    joints43: measured joints in the order of qpos[7:50]; imu_quat: pelvis attitude (w, x, y, z).
    The held part is a point mass at part_com in the wrist frame; part_kg 0 or None leaves it out.
    data: one MjData kept by the caller (reused, not created per call); the simulation is never stepped."""
    if data is None:
        data = mj.MjData(model)
    d = data
    d.qpos[:] = 0.0; d.qpos[3:7] = np.asarray(imu_quat, float); d.qpos[7:7 + len(joints43)] = np.asarray(joints43, float)
    d.qvel[:] = 0.0; d.qacc[:] = 0.0
    mj.mj_kinematics(model, d); mj.mj_comPos(model, d)
    b = np.zeros(model.nv)
    mj.mj_rne(model, d, 0, b)
    if part_kg:
        jp = np.zeros((3, model.nv))
        point = d.xpos[wrist_body] + d.xmat[wrist_body].reshape(3, 3) @ np.asarray(part_com, float)
        mj.mj_jac(model, d, jp, None, point, wrist_body)
        b = b - jp.T @ np.array([0.0, 0.0, -float(part_kg) * 9.81])     # same as LQ.part_generalized (wrist frame centre)
    dofs = np.array([model.joint(n).dofadr[0] for n in ALL_WAIST])
    return np.asarray(b, float)[dofs]


class WaistLaw:
    """Offsets of the waist roll and pitch feedforward since the first call (the reference)."""

    def __init__(self, model, part_kg, part_com, wrist_body):
        self.m = model
        self.part_kg = None if part_kg is None else float(part_kg)
        self.part_com = None if part_com is None else np.asarray(part_com, float)
        self.wrist = int(wrist_body)
        self.ref = None
        self.last = None
        self._data = mj.MjData(self.m)                  # one object kept for every call
        self.added = dict(calls=0, roll_nm=0.0, pitch_nm=0.0)      # for the log: number of calls, largest added torque of each joint before the clip

    def gravity(self, joints43, imu_quat):
        return nominal_gravity(self.m, joints43, imu_quat, self.part_kg, self.part_com, self.wrist, data=self._data)

    def offset(self, joints43, imu_quat):
        """Change of the (roll, pitch) gravity torque since the first call: zero at the reference (no jump)."""
        g = self.gravity(joints43, imu_quat)
        if self.ref is None:
            self.ref = g.copy()
        self.last = g - self.ref
        a = self.added; a.update(calls=a['calls'] + 1, roll_nm=max(a['roll_nm'], abs(float(self.last[1]))), pitch_nm=max(a['pitch_nm'], abs(float(self.last[2]))))
        return self.last[1:]
