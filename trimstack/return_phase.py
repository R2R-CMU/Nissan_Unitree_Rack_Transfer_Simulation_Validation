"""Return phase (S0-17, first piece: the hand-back of the legs from the hold law to SONIC). DEFAULT OFF: TRIM_RETURN_STAND=1.

Sensors only (joints, rates, gyro, IMU quaternion, the applied leg torques of the hold law, foot slip from the caller); no privileged
simulator state is read here.

Shadow (from the take-over to the hand-back): SONIC is fed every control tick with the real measurements and velocity command 0.
Its output is not applied; it goes to the log. Its last-action entry at every tick is the action inverted from the torque REALLY
applied at that tick (hold law): target = q + (tau + kd*qd)/kp, action = (target - default)/scale (non-leg joints: target = measured).
So its 10-frame history is real at the hand-back, without a gap.

Hand-back (at the continuation's end tick):
  check  the last CHECK_WIN_S of the shadow (full window, state 'shadow' only): per leg joint, the mean of SONIC minus the hold torque
         over that window must not exceed LIMIT_MEAN_NM (10 Nm). Above it: FAILED, the hold law stays (no blend). The movement of
         SONIC's torque is logged, not checked.
  blend  BLEND_S, smoothstep weight w from 0 to 1: legs = (1 - w) * hold torque + w * SONIC torque.
  stand  STAND_S under SONIC alone (w = 1). Reference: the posture at the take-over, heading held, velocity 0.
  done.
Failure exits (blend and stand): body rotation from the take-over attitude above ROT_FAIL_DEG, or foot slip above SLIP_FAIL_M, set
the weight ramps to SONIC over RAMP_FAIL_S (0.1 s) and log FAILED; there is no way back to the hold law.

Known limit (this piece): legs only. The waist and arms keep the caller's commands (the arm keeps its own target).
"""
import os
import time
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation as Rot

CHECK_WIN_S = 0.5
SONIC_DT = 0.02        # SONIC runs at the navigation rate (50 Hz); between its calls the PD law uses its last targets
BLEND_S = 1.5
STAND_S = 5.0
ROT_FAIL_DEG = 5.0
RAMP_FAIL_S = 0.1     # at a failure exit the weight ramps to 1 over this time (no step)
LIMIT_MEAN_NM = 10.0  # S0-17 coordinator decision: no SONIC-controlled quiet windows exist to derive a movement limit; the check is
                      # |mean(SONIC - hold)| per leg joint over the last CHECK_WIN_S of the shadow <= this value (registered)
SLIP_FAIL_M = 0.015
ENV = 'TRIM_RETURN_STAND'


def enabled():
    return os.environ.get(ENV, '0') == '1'


def smooth_weight(s, span):
    """Smoothstep from 0 at s = 0 to 1 at s = span (clipped)."""
    x = float(np.clip(s / span, 0.0, 1.0))
    return x * x * (3.0 - 2.0 * x)


def rotation_deg(quat_wxyz, ref_wxyz):
    """Angle (deg) between two attitudes given as wxyz quaternions."""
    a = Rot.from_quat([quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]])
    b = Rot.from_quat([ref_wxyz[1], ref_wxyz[2], ref_wxyz[3], ref_wxyz[0]])
    return float(np.degrees((a.inv() * b).magnitude()))


class ReturnPhase:
    def __init__(self, model, weights_dir, leg_ids, leg_lim, log=print, tracker=None):
        from .unloaded import sonic
        self.sonic = sonic
        self.m = model
        self.leg_ids = np.asarray(leg_ids, int)
        self.leg_lim = np.asarray(leg_lim, float)
        self.log = log
        self.trk = tracker if tracker is not None else sonic.SonicTracker(model, weights_dir)
        self.limit = np.full(12, LIMIT_MEAN_NM)
        self._applied_prev = None
        self.w_last = 0.0
        self.t_fail = None
        self.w_fail0 = 0.0
        self.quat0 = None
        self.ref_q = None
        self.ref_v = np.zeros((10, 29))
        self.data = None
        self.state = 'idle'
        self.reason = ''
        self.failed = False
        self.fail_cause = None
        self.full_sonic = False
        self.rows = []
        self.shadow_win = deque(maxlen=4096)     # (t, SONIC torque, hold torque) per tick of the shadow
        self.call_ms = []                        # time per SONIC call (ms), for the report
        self.check = None
        self.n_shadow = 0
        self._last_call = None

    # SONIC input layout (bus): qpos[7:50] = 43 joints (index qadr - 7), qvel[6:49] = 43 rates (index vadr - 6)
    def _data(self, joints43, rates43, gyro, quat):
        import mujoco as mj
        if self.data is None:
            self.data = mj.MjData(self.m)
        d = self.data
        d.qpos[3:7] = quat
        d.qpos[7:50] = joints43
        d.qvel[6:49] = rates43
        d.qvel[3:6] = gyro
        return d

    def _due(self, t):
        return self._last_call is None or float(t) - self._last_call >= SONIC_DT - 1e-9

    def _action_from_applied(self, joints43, rates43, tau12):
        """Network action (network order) that gives, with the PD law, the torque tau12 on the legs; non-leg joints: target = measured."""
        s = self.sonic
        q = np.asarray(joints43, float)[self.trk.qadr - 7]
        qd = np.asarray(rates43, float)[self.trk.vadr - 6]
        tg = q.copy()
        tg[:12] = q[:12] + (np.asarray(tau12, float) + s.KD[:12] * qd[:12]) / s.KP[:12]
        act_name = (tg - s.HOME) / s.SCALE
        return act_name[s.TO_CODE]

    def _sonic_torque(self, joints43, rates43):
        s = self.sonic
        q = np.asarray(joints43, float)[self.trk.qadr - 7]
        qd = np.asarray(rates43, float)[self.trk.vadr - 6]
        return (s.KP * (self.trk.targets - q) - s.KD * qd)[:12]

    def begin_shadow(self, t, joints43, quat):
        """Start of the shadow at the take-over: the reference posture and attitude are the take-over ones."""
        self.t_begin = float(t)
        self._retake_reference(joints43, quat)
        self.trk.history.clear()
        self.trk.calls = 0
        self._last_call = None
        self.state = 'shadow'
        self.log('return phase: shadow from %.3f s (SONIC fed every tick, output logged only)' % t)

    def observe(self, t, joints43, rates43, gyro, quat, applied12):
        """One shadow tick: SONIC sees the real sensors and the action inverted from the applied hold torque."""
        if self.state != 'shadow':
            return
        if not all(np.all(np.isfinite(np.asarray(v, float))) for v in (joints43, rates43, gyro, quat, applied12)):
            self._fail_now(t, 'non-finite sensor or torque input in the shadow')
            return
        self._applied_prev = np.asarray(applied12, float).copy()
        if self._due(t):
            d = self._data(joints43, rates43, gyro, quat)
            self.trk.action = self._action_from_applied(joints43, rates43, applied12)
            t0 = time.perf_counter()
            self.trk.update(d, self.ref_q, self.ref_v, np.tile(self.quat0, (10, 1)))
            self.call_ms.append((time.perf_counter() - t0) * 1e3)
            self._last_call = float(t)
        tau_s = self._sonic_torque(joints43, rates43)
        self.shadow_win.append((float(t), tau_s.copy(), np.asarray(applied12, float).copy()))
        self.n_shadow += 1

    def _retake_reference(self, joints43, quat):
        """Reference posture and attitude for SONIC, taken now (at the take-over or at the hand-back)."""
        self.quat0 = np.asarray(quat, float).copy()
        q_now = np.asarray(joints43, float)[self.trk.qadr - 7].copy()
        self.ref_q = np.tile(q_now, (10, 1))
        self.ref_v = np.zeros((10, 29))

    def _fail_now(self, t, why):
        if self.failed and self.reason:            # the first failure keeps its reason and cause
            self.state = 'done'
            return
        self.state = 'done'; self.failed = True
        self.fail_cause = '%s at %.3f s' % (why, t)
        self.reason = 'FAILED: return phase: %s' % self.fail_cause
        self.log(self.reason)

    def handback_start(self, t, joints43, quat):
        """At the continuation's end tick: reference re-taken, then the check over the last CHECK_WIN_S of the shadow.
        True = go on to the blend."""
        if self.state != 'shadow' or self.failed:
            self._fail_now(t, 'hand-back from state %s (only the shadow may hand back)' % self.state)
            return False
        win = [(tt, a, b) for tt, a, b in self.shadow_win if tt >= t - CHECK_WIN_S - 1e-9]
        span = (win[-1][0] - win[0][0]) if len(win) >= 2 else 0.0
        if len(win) < 2 or span < CHECK_WIN_S - 0.01:
            self._fail_now(t, 'check window not full (%d ticks, %.3f s of %.1f s)' % (len(win), span, CHECK_WIN_S))
            return False
        S_ = np.array([a for _, a, _ in win]); H_ = np.array([b for _, _, b in win])
        if not (np.all(np.isfinite(S_)) and np.all(np.isfinite(H_))):
            self._fail_now(t, 'non-finite torques in the check window')
            return False
        move = np.max(np.abs(S_ - S_.mean(axis=0)), axis=0)
        mism = (S_ - H_).mean(axis=0)
        self.check = dict(move=move, mean_minus_hold=mism, ticks=len(win))
        self._retake_reference(joints43, quat)
        self.log('return phase check over last %.1f s (%d ticks): mean SONIC-minus-hold %s Nm (limit %.1f); movement %s Nm (logged)'
                 % (CHECK_WIN_S, len(win), np.round(mism, 2).tolist(), LIMIT_MEAN_NM, np.round(move, 4).tolist()))
        if np.any(np.abs(mism) > self.limit):
            self._fail_now(t, 'check: |mean SONIC-minus-hold| above %.1f Nm on joints %s' % (LIMIT_MEAN_NM, np.where(np.abs(mism) > self.limit)[0].tolist()))
            return False
        self.state = 'blend'; self.t_blend = float(t)
        return True

    def step(self, t, joints43, rates43, gyro, quat, hold12, slip_m=0.0):
        """Hand-back tick (blend, stand). Returns (legs torque (12), reason). The phase is over when state is 'done'.
        SONIC's last action is inverted from the torque applied at the previous tick (the blended one), so the history is real."""
        hold = np.asarray(hold12, float)
        if self.state == 'done':
            return hold, self.reason
        if not all(np.all(np.isfinite(np.asarray(v, float))) for v in (joints43, rates43, gyro, quat, hold, slip_m)):
            self._fail_now(t, 'non-finite input in the hand-back')
            return hold, self.reason
        if self._due(t):
            d = self._data(joints43, rates43, gyro, quat)
            if self._applied_prev is not None:
                self.trk.action = self._action_from_applied(joints43, rates43, self._applied_prev)
            t0 = time.perf_counter()
            self.trk.update(d, self.ref_q, self.ref_v, np.tile(self.quat0, (10, 1)))
            self.call_ms.append((time.perf_counter() - t0) * 1e3)
            self._last_call = float(t)
        tau_s = self._sonic_torque(joints43, rates43)
        rot = rotation_deg(quat, self.quat0)
        row = dict(t=round(float(t), 4), state=self.state, w=0.0, rot_deg=round(rot, 3), slip_mm=round(1e3 * float(slip_m), 2),
                   hold=[round(float(x), 3) for x in hold], sonic=[round(float(x), 3) for x in tau_s])
        if not self.full_sonic and (rot > ROT_FAIL_DEG or abs(float(slip_m)) > SLIP_FAIL_M):
            why = 'body rotation %.2f deg' % rot if rot > ROT_FAIL_DEG else 'foot slip %.1f mm' % (1e3 * float(slip_m))
            self.full_sonic = True; self.failed = True
            self.fail_cause = '%s at %.3f s' % (why, t)
            self.t_fail = float(t); self.w_fail0 = self.w_last
            self.log('FAILED: return phase %s at %.3f s: weight ramps to SONIC over %.1f s, no way back' % (why, t, RAMP_FAIL_S))
        if self.full_sonic:
            w = self.w_fail0 + (1.0 - self.w_fail0) * smooth_weight(float(t) - self.t_fail, RAMP_FAIL_S)
            if self.state == 'blend' and float(t) - self.t_fail >= RAMP_FAIL_S:
                self.state = 'stand'; self.t_stand = float(t)
        elif self.state == 'blend':
            w = smooth_weight(float(t) - self.t_blend, BLEND_S)
            if float(t) - self.t_blend >= BLEND_S - 1e-9:
                w = 1.0
                self.state = 'stand'; self.t_stand = float(t)
        else:
            w = 1.0
        legs = (1.0 - w) * hold + w * tau_s
        if self.state == 'stand' and w >= 1.0 and float(t) - self.t_stand >= STAND_S:
            self.state = 'done'
            self.reason = ('FAILED: return phase: %s (SONIC at full weight after the failure exit)' % self.fail_cause if self.failed
                           else 'return phase complete (stand %.1f s)' % STAND_S)
            self.log(self.reason)
        legs = np.clip(legs, -self.leg_lim, self.leg_lim)
        self._applied_prev = legs.copy()
        self.w_last = w
        row['w'] = round(float(w), 4)
        row['legs'] = [round(float(x), 3) for x in legs]
        row['state'] = self.state
        self.rows.append(row)
        return legs, (self.reason if self.state == 'done' else '')
