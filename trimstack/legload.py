"""Leg-load odometry L2 (switch TRIM_LEG_LOAD=1; default off, module not imported otherwise).

Plan: PREREG_legload_L2.txt and the corrected own implementation (lead/odofix/own_load_v2.py, l2_own_v2.py; 35 walks agree within 0.05 mm).
Per 20 ms block:
- joints: the LAST sample of the block (the program's rule);
- torque: the block mean of the commands the policy returned in the block (commands already sent; ring, see ring_push);
- feet: ankle origins, base frame, turned by the attitude (no second rotation);
- load per foot: static wrench at the ankle from J^T w = g - tau (6 leg joints, 6x6 ankle Jacobian, damped least squares with
  lambda squared = 1e-6 added to J J^T); g = qfrc_bias at zero speed; Fz = w_z clipped at 0; accelerations neglected;
- position increment = minus the horizontal motion of the foot with the larger Fz. No anchor, window, height rule, constant.
Limits: only the position increments; x is the program's own value when published (the caller decides, as for the swap odometry).
Assumptions and limits as in PREREG_legload_L2_noise_v1.txt: commanded torque, not a measured motor torque.
"""
from collections import deque

import numpy as np
import mujoco as mj

LAM_SQ = 1e-6          # lambda squared (the plan text's damping, 1e-3 as lambda; see L2_PAGE_v1.txt)
RING = 20              # commands kept (one block)
NAN_REFUSED = 'nonfinite'
NORMAL_REFUSED = 1     # the first block of a walk is calculated before RING commands have been returned
LOAD_N = 50., 1000.    # A block whose larger foot load lies outside is no measurement. Seen in four recorded runs of the simulation (standing and slow walking, 6905 blocks, part of 0.135 kg): 89 to 461 N. Lower limit: straight knees or a flight
                       # phase give almost 0. Upper limit: the robot weighs 337 N, the largest load seen is 1.4 times that; 3 times the weight does not happen at this pace, so the calculation is wrong then. Another gait or a heavy part needs new values.

LOW_LOAD = 'both feet below %.0f N' % LOAD_N[0]
LOW_ROW = 10           # So many blocks in a row (0.2 s) can be a flight phase: in the air for 0.2 s means a jump of 49 mm (g t^2 / 8), more is no walk. Longer rows come from wrong data (torques of zero or of other joints, wrong sign, joints or attitude
                       # wrong: 54 to 623 blocks in a row in the replay of a recorded walk). Not a measured number: in the recorded walks no block at all had so little load. Straight knees for longer than this count as an error as well.


def is_rule(why):
    """The reason of unusable(): a rule of ours (True), or a fault of the data or of the program? A rule is only that no foot stood firmly, measured with good data and with nothing else wrong; everything else is an error."""
    return str(why).startswith(LOW_LOAD)


class LegLoad:
    def __init__(self, model):
        self.m = model
        self.d = mj.MjData(model)
        self.act_jnt = [model.actuator_trnid[i, 0] for i in range(43)]
        self.qadr = [model.jnt_qposadr[j] for j in self.act_jnt]
        self.dofa = [model.jnt_dofadr[j] for j in self.act_jnt]
        self.leg = {'L': list(range(0, 6)), 'R': list(range(6, 12))}
        self.ank = {'L': model.body('left_ankle_roll_link').id, 'R': model.body('right_ankle_roll_link').id}
        self.ring = deque(maxlen=RING)
        self.prevF = None
        self.p = np.zeros(2)
        self.rows = []
        self.refused = 0
        self.refused_later = 0    # of these after the first calculated block: not the normal one of the start (a walk that starts with a full ring has no normal one)
        self.switch_count = 0
        self.dropped = 0          # commands that were not taken into the ring: the mean of the block would reach back to an older command
        self.no_load = 0          # blocks refused because a load was not finite or the larger one was outside LOAD_N; the next good block spans the gap
        self.bad_load = 0         # of these with a load that is not finite or too large: the calculation is wrong (the others: too little load, the rule)
        self.low_row = self.low_longest = 0      # blocks with too little load since the last good block, and the largest such number of the walk
        self.fresh = 0            # good commands since the last block
        self.last_good = False
        self.stopped = False      # set after the gate: the position is not needed any more

    def reset(self, p0):
        """Start of the walk (the program's start value, e.g. [x_rack, y_rack]). The ring is NOT cleared: it is filled by the carry
        with the commands already returned, before this block runs."""
        self.p = np.asarray(p0, float).copy(); self.prevF = None

    def ring_push(self, cmd43):
        """Called with every command the carry returns (43 values, Nm), after the tick's block computation. Keeps the last RING.
        TIMING (corrected after the review of aa325db1fad7c384e): navigation runs its block at ms % 20 == 0, so the ring holds exactly the
        commands of the offline torque block (rows 20K-20 .. 20K-1). The joints and the attitude are one row later than in the offline
        rows, so the 'one-tick shift' of earlier notes applies to the joints and attitude, not to the torque. Not verified on the live
        program yet (see the whole-walk replay); l2_shift_v1_live.out is NOT the live result."""
        c = np.asarray(cmd43, float)
        if c.shape == (43,) and np.all(np.isfinite(c)):
            self.ring.append(c[:12].copy()); self.fresh += 1
        else:
            self.dropped += 1

    def block_torque(self):
        """Mean of the commands returned in the block (the ring holds only commands already sent). To be called once for each block: None unless RING good commands came since the last call, so an old torque is never used again."""
        fresh, self.fresh = self.fresh, 0
        if len(self.ring) < RING or fresh < RING:
            return None
        return np.mean(np.array(self.ring), axis=0)

    def _feet(self, quat, q43):
        d = self.d
        d.qpos[:] = self.m.qpos0; d.qpos[3:7] = quat
        for i in range(43):
            d.qpos[self.qadr[i]] = q43[i]
        mj.mj_kinematics(self.m, d)
        return np.array([d.xpos[self.ank['L']], d.xpos[self.ank['R']]])

    def _loads(self, quat, q43, tau12):
        d = self.d
        d.qpos[:] = self.m.qpos0; d.qpos[3:7] = quat
        for i in range(43):
            d.qpos[self.qadr[i]] = q43[i]
        d.qvel[:] = 0.
        mj.mj_forward(self.m, d)
        g = d.qfrc_bias.copy()
        out = {}; self._finite = True
        for s in 'LR':
            cols = [self.dofa[i] for i in self.leg[s]]
            jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv))
            mj.mj_jacBody(self.m, d, jp, jr, self.ank[s])
            Jm = np.vstack([jp[:, cols], jr[:, cols]])
            r = g[cols] - tau12[self.leg[s]]
            w = np.linalg.solve(Jm @ Jm.T + LAM_SQ * np.eye(6), Jm @ r)
            self._finite = self._finite and bool(np.isfinite(w[2]))
            out[s] = max(0.0, float(w[2]))       # a load that is not finite becomes 0 here: counted in update
        return out

    def unusable(self):
        """'' or the reason why the position is no measurement. The caller then has no position at all: the program's own y never takes its place.
        The counts run over the WHOLE walk, on purpose not only since the program last wrote an absolute position: none is allowed except one refused block before the first calculated one. So one block of 20 ms with both feet below LOAD_N[0] (flight phase) ends the run at the gate.
        This is stricter than the geometry needs: a gap loses nothing while the same foot stands, because the next good block measures from the last good one; but which foot stood in the gap is not known.
        Two kinds, see is_rule: LOW_LOAD is given only if nothing else is wrong and never for more than LOW_ROW blocks in a row; if both occur, the error counts."""
        if self.stopped:
            return 'stopped at the gate'
        if not self.rows and not self.no_load:
            return 'no block was calculated (%d refused)' % self.refused
        for n, normal, what in ((self.refused, NORMAL_REFUSED, 'blocks refused'), (self.refused_later, 0, 'blocks refused after the first calculated one'), (self.dropped, 0, 'commands not usable'),
                                (self.bad_load, 0, 'blocks with a load that is not finite or above %.0f N' % LOAD_N[1])):
            if n > normal:
                return '%d %s, normal is %d' % (n, what, normal)
        if not np.all(np.isfinite(self.p)):
            return 'the position is not finite'
        if self.low_longest > LOW_ROW:
            return 'too little load on both feet in %d blocks in a row, a flight phase has at most %d: wrong data' % (self.low_longest, LOW_ROW)
        low = self.no_load - self.bad_load
        return '%s in %d blocks, normal is 0' % (LOW_LOAD, low) if low else ''

    def update(self, quat, q43_last, tau12_block):
        """One 20 ms block. Returns the position (2,) in the program's frame after this block."""
        q43_last = np.asarray(q43_last, float)
        if tau12_block is None or not (np.all(np.isfinite(q43_last)) and np.all(np.isfinite(tau12_block)) and np.all(np.isfinite(quat)) and abs(np.linalg.norm(quat) - 1.) < 1e-3):
            self.refused += 1; self.refused_later += bool(self.rows or self.no_load); self.last_good = False
            return self.p.copy()
        F = self._feet(quat, q43_last)
        Fz = self._loads(quat, q43_last, np.asarray(tau12_block, float))
        fz = np.array([Fz['L'], Fz['R']])
        self.last_good = self._finite and LOAD_N[0] <= float(fz.max()) <= LOAD_N[1]
        if not self.last_good:
            low = self._finite and float(fz.max()) <= LOAD_N[1]
            self.no_load += 1; self.bad_load += not low; self.low_row += low; self.low_longest = max(self.low_longest, self.low_row)
            return self.p.copy()
        self.low_row = 0
        if self.prevF is not None:
            s = int(np.argmax(fz))
            self.p = self.p - (F[s, :2] - self.prevF[s, :2])
        self.prevF = F
        self.rows.append(dict(p=[float(self.p[0]), float(self.p[1])], fz=[float(fz[0]), float(fz[1])]))
        return self.p.copy()
