"""DEVELOPMENT stand arms for the insert bench (insert_bench --stand gate|hold|nominal). Development only; gate pending.

The legs run the transfer's own navigation stand (carry.TransferMission, stage 'stand_test', zero velocity command) on
sensor inputs only, built the way engine.py builds them: joints qpos[7:50], joint rates qvel[6:49], pelvis IMU gyro and
accelerometer sensors. The arms and hand stay on the planner's PD law. Truth pelvis pose is logged for evaluation only.

Warm start (default for the stand arms; --stand-cold reproduces the cold start): the pelvis tilt, height and the
12 leg joints are set from a recorded settled loaded stand (validation/insert_tail_study/warm_start_settled_stand.json,
a development stand-test record, pitch -1.89 deg, roll 1.10 deg, z 783.9 mm). The stand lead-in (lead_s) runs before the gate.

Arms:
  gate:    SONIC stand throughout; the level gate waits on the stand; insert planned from the measured base.
  hold:    as gate, but after the gate the legs switch to a joint PD hold at the measured encoder posture for the rest of
           the run (static stance hold, no SONIC). Balance is checked by the truth record, not assumed.
  nominal: fixed SONIC stand (cold), nominal planner base (superseded; kept for the record).

Stand-ins (labelled; identical in both arms):
  STAND-IN 1: the navigation seed range, lateral and yaw are the draw's planner base x, y and yaw (nominal dock fit), not the
              head-depth fit. The bench has no head camera.
  STAND-IN 2: the integrated IMU and navigation seed attitude is the warm-start settled attitude (warm) or the draw's
              planner base attitude (cold). It never reads the executed (truth) base.
  STAND-IN 3: the warm-start joints and pelvis tilt are a recorded settled stand, not a live measured state.
The warm start keeps the executed base (docking error) and changes only the recorded tilt, height and 12 leg joints.
The waist and the arms stay on the hold posture.
"""
import json
import os

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

from . import transfer_place as tplace
from .insert_bench import DT, DOCK_BASE, tilt_base
from .unloaded import sonic

STAND_REF = 'hold'   # SONIC arm/waist reference for the bench stand; see StandLegs

CHUNK_S = 0.1          # gate sampling: one IMU sample per chunk of the bench run (10 Hz; the gate window is 1 s)


def load_warm(path):
    """Settled stance for the warm start: the recorded pitch, roll and height change (relative to the dock height), and the
    43 recorded joints. Applied onto the executed base by insert_bench.Bench.reset (docking error kept)."""
    w = json.loads(open(path).read())
    dz_m = float(w['pelvis_z_m']) - float(DOCK_BASE[2])
    return dict(dz_m=dz_m, joint_qpos=np.asarray(w['joint_qpos_43'], float),
                pitch_deg=float(w['pelvis_pitch_deg']), roll_deg=float(w['pelvis_roll_deg']), z_m=float(w['pelvis_z_m']),
                source_time_s=float(w['source_time_s']))


class StandLegs:
    """Leg torques for one bench run. Called once per 1 kHz bench tick (insert_bench.Bench.run)."""

    def __init__(self, root, weights, seed_quat, rng, lat, joints, plan_s, m, order, t0, ref='hold'):
        from .carry import TransferMission, held_indices
        self.nav = TransferMission(root, weights, dest_slot='D01')
        self.nav._new_skill(np.asarray(seed_quat, float), -float(rng), float(lat), float(rng), 0., joints)
        if os.environ.get('TRIM_STAND_YAW_HOLD', '0') == '1':
            # DEVELOPMENT (NOTES 39bh, --yaw-hold, default off): hold the heading the stand starts with (IMU-integrated yaw)
            self.nav.skill.yaw_hold = float(self.nav.skill.yaw_u)
        self.nav.plan = [('stand', float(plan_s))]
        self.nav.stage = 'stand_test'
        self.m = m
        self.order = np.asarray(order, int)                  # actuator -> joint index
        # SONIC arm/waist reference. 'hold' (the engine's TRIM_CARRY_REF=hold, used by the loaded dev records): before each
        # tick the carry sets job.targetq[jid] = target[j] for jid in arm.order that are SONIC arm/waist refs, with the
        # held posture as the target. Navigation's _new_skill already holds the arms at encoder values, so in practice the
        # change moves the waist reference (12-14) from HOME to the stand-start waist angles. 'home' skips the loop.
        if ref not in ('hold', 'home'):
            raise ValueError('ref must be hold or home')
        self.ref = ref
        held = set(int(i) for i in held_indices(m).tolist())
        self.ref_ids = set(int(m.actuator(n).id) for n in sonic.NAMES[12:] if int(m.actuator(n).id) in held)
        self.ref_tq = np.asarray(joints, float)[self.order] if ref == 'hold' else None   # actuator order
        self.ids = np.array([int(m.actuator(n).id) for n in sonic.NAMES[:12]])
        self.imu = np.asarray(seed_quat, float).copy()      # policy-side IMU attitude (integrated from the gyro sensor)
        self.t0 = float(t0)
        self.hold_tq = None                                  # actuator-order joint targets once the static hold starts
        self.hold_t = None
        self.trace = []                                      # [t, z, pitch, roll, x, y, yaw, imu_pitch, imu_roll, mode] (truth)
        self.fail = None
        self.k = 0
        self.yaw_start = float(self.nav.skill.yaw_u)   # policy-side heading at the stand start (IMU-integrated)
        self.auto_hold = False      # DEVELOPMENT (NOTES 39bl, --standoff-raise, default off): a navigation stage failure
        self.abort = None           # switches the legs to the static hold on the next tick (stop-and-hold); see legs()

    def switch_to_hold(self, d):
        """Static stance hold: the legs' PD targets are the measured encoder posture (actuator order) at this tick."""
        self.hold_tq = np.asarray(d.qpos[7:50], float)[self.order]
        self.hold_t = float(d.time)

    def legs(self, d):
        t = float(d.time)
        joints = d.qpos[7:50].copy()
        rates = d.qvel[6:49].copy()
        gyro = d.sensor('imu-pelvis-angular-velocity').data.copy()
        accel = d.sensor('imu-pelvis-linear-acceleration').data.copy()
        mj.mju_quatIntegrate(self.imu, gyro, DT)
        if self.auto_hold and self.hold_tq is None and self.nav.stage != 'stand_test':
            # DEVELOPMENT (--standoff-raise): the navigation left its stand stage (fall, tilt limit): the legs switch to the
            # static joint hold on this tick, so the stand never runs with zero torque. Recorded as the abort reason.
            self.switch_to_hold(d)
            self.abort = dict(t=round(t, 4), reason='navigation stage ' + str(self.nav.stage), skill_mode=str(self.nav.skill.mode))
        if self.hold_tq is None:
            if self.ref_tq is not None:
                tq = self.nav.skill.job.targetq
                for j, jid in enumerate(self.order):
                    if int(jid) in self.ref_ids:
                        tq[int(jid)] = self.ref_tq[j]
            tau, status = self.nav.step(t, joints, rates, gyro, accel, None, None)
            if self.fail is None and (self.nav.stage != 'stand_test' or status.get('fail')):
                self.fail = dict(t=round(t, 3), stage=self.nav.stage, reason=str(status.get('reason', '')))
            tau = np.asarray(tau, float)
        else:
            full = np.zeros(43)
            full[self.ids] = self.hold_tq[self.ids]
            tau = np.asarray(self.nav._torque(full, joints, rates), float)     # navigation's joint PD law, leg gains
        self.k += 1
        if self.k % 10 == 0:
            q = d.qpos[3:7].copy()                           # pelvis truth (wxyz)
            roll, pitch = tplace.imu_roll_pitch(q)
            yaw = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')[0]
            iroll, ipitch = tplace.imu_roll_pitch(self.imu)
            self.trace.append([round(t, 4), round(float(d.qpos[2]), 5), round(float(np.degrees(pitch)), 3),
                               round(float(np.degrees(roll)), 3), round(float(d.qpos[0]), 5), round(float(d.qpos[1]), 5),
                               round(float(np.degrees(yaw)), 3), round(float(np.degrees(ipitch)), 3),
                               round(float(np.degrees(iroll)), 3), 'hold' if self.hold_tq is not None else 'sonic',
                               *self._policy_row(q)])
        return tau[self.ids]

    def _policy_row(self, q_truth):
        """Evaluation-side columns (never fed back): the policy's gyro-integrated yaw and the leg odometry position and
        unwrapped heading, to compare with the truth yaw and base x, y in the trace (development drift study)."""
        ysen = Rotation.from_quat([self.imu[1], self.imu[2], self.imu[3], self.imu[0]]).as_euler('ZYX')[0]
        sk = self.nav.skill
        p = getattr(sk, 'p', None)
        ox, oy = (float(p[0]), float(p[1])) if p is not None else (float('nan'), float('nan'))
        oyaw = getattr(sk, 'yaw_u', None)
        return [round(float(np.degrees(ysen)), 3), round(ox, 5), round(oy, 5),
                round(float(np.degrees(oyaw)), 3) if oyaw is not None else float('nan')]


SETTLE_WAIT = os.environ.get('TRIM_PLACE_SETTLE_WAIT', '0') == '1'   # DEVELOPMENT, default off: plan after a yaw settle


class SettleWait:
    """Settle wait before planning: done when the gyro-integrated yaw rate, over the last `window_s`, is below
    `thr_deg_s`, or at `timeout_s`. Sensor-only: the input is the pelvis IMU yaw."""

    def __init__(self, thr_deg_s=0.5, window_s=1.0, timeout_s=10.0):
        self.thr = float(thr_deg_s)
        self.window = float(window_s)
        self.timeout = float(timeout_s)
        self.t0 = None
        self.hist = []          # [t, yaw_rad (unwrapped)]
        self.rate = None
        self.status = 'wait'

    def update(self, t, yaw_rad):
        if self.t0 is None:
            self.t0 = float(t)
        self.hist.append([float(t), float(yaw_rad)])
        t_old = float(t) - self.window
        past = [h for h in self.hist if h[0] <= t_old]
        if past:
            t1, y1 = past[-1]
            self.rate = abs(np.degrees(float(yaw_rad) - y1)) / max(float(t) - t1, 1e-9)
            if self.rate < self.thr:
                self.status = 'settled'
        if self.status == 'wait' and float(t) - self.t0 >= self.timeout:
            self.status = 'timeout'
        return self.status


def _unwrapped_yaw(legs):
    """Gyro-integrated yaw of the stand, unwrapped over the stand (kept on the legs object)."""
    y = _imu_yaw(legs.imu)
    last = getattr(legs, '_yaw_last', None)
    off = getattr(legs, '_yaw_off', 0.)
    if last is not None:
        dy = y - last
        if dy > np.pi:
            off -= 2 * np.pi
        elif dy < -np.pi:
            off += 2 * np.pi
    legs._yaw_last, legs._yaw_off = y, off
    return y + off


def _imu_yaw(q_wxyz):
    q = np.asarray(q_wxyz, float)
    return float(Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')[0])


def make_stand_fn(root, weights, draw_base, mode, pre_s, plan_s, warm=None, lead_s=1.5, hold_at='gate', settle_wait=None,
                  tilt_gate=None):
    """stand_fn(bench, hold_a, hold_f, times, poses) for insert_bench.run_variant.
    mode 'gate' (SONIC throughout) or 'hold' (SONIC until the gate, then the static hold), warm (load_warm dict) or None
    for the cold start; 'nominal' is a fixed cold stand of pre_s."""
    draw_base = np.asarray(draw_base, float)
    rng = -float(draw_base[0])                                   # STAND-IN 1: range from the draw's planner base
    lat = float(draw_base[1])
    heading = Rotation.from_quat([draw_base[4], draw_base[5], draw_base[6], draw_base[3]]).as_euler('ZYX')[0]

    def stand(bench, hold_a, hold_f, times, poses):
        d = bench.d
        t0 = float(d.time)
        seed = tilt_base(draw_base, 0., warm['pitch_deg'], warm['roll_deg'])[3:7] if warm is not None else draw_base[3:7]   # STAND-IN 2
        legs = StandLegs(root, weights, seed, rng, lat, d.qpos[7:50].copy(), plan_s, bench.m, bench.order, t0, ref=STAND_REF)
        bench.stand = legs
        info = dict(mode=mode, warm=warm is not None, pre_s=pre_s, lead_s=lead_s if warm is not None else 0.,
                    plan_s=plan_s, sonic_ref=STAND_REF, draw_base=[round(float(v), 5) for v in draw_base],
                    stand_in=dict(range_m=round(rng, 5), lateral_m=round(lat, 5), yaw_deg=round(float(np.degrees(heading)), 4),
                                  imu_seed='warm settled stand attitude' if warm is not None else 'draw planner base attitude',
                                  fit='draw planner base (no head fit in the bench)',
                                  warm_source=None if warm is None else dict(time_s=warm['source_time_s'], pitch_deg=warm['pitch_deg'],
                                                                             roll_deg=warm['roll_deg'], z_m=warm['z_m'])),
                    legs=legs, measured_base=None, failed=None)
        hold = (np.repeat(hold_a, 2, 0), np.repeat(hold_f, 2, 0))
        if mode == 'nominal':
            bench.run('stand', pre_s, hold[0], hold[1], times, poses)
            info.update(gate=None, wait_s=round(float(d.time) - t0, 3))
            return info
        if warm is not None and lead_s > 0:
            bench.run('stand', lead_s, hold[0], hold[1], times, poses)          # SONIC lead-in from the settled stance
        if mode == 'hold' and hold_at == 'lead_end':
            # DIAGNOSTIC (not the gate arm): static hold from the end of the lead-in, measured posture at that tick.
            legs.switch_to_hold(d)
            info['hold_start_t'] = round(float(d.time), 4)
            info['hold_at'] = 'lead_end (diagnostic, gate not used)'
        t_gate = float(d.time)
        skip_gate = mode == 'hold' and hold_at == 'lead_end'     # diagnostic: no gate, the measured base at the lead-in end
        status, why = 'ready', None      # local: whether to take the measured base (the gate record below says what ran)
        if not skip_gate:
            # DEVELOPMENT (--milestone-tilt, NOTES 39ae amendment): the tilt rule (settled attitude, |pitch| <= TILT_MAX_DEG,
            # |roll| <= LEVEL_ROLL_ABS_DEG) instead of the planner's pitch band; the measured base carries the IMU roll and pitch
            gate = tplace.LevelGate(t_gate, tilt=tplace.TILT_GATE if tilt_gate is None else bool(tilt_gate))
            status, why = 'wait', None
            while True:
                bench.run('stand', CHUNK_S, hold[0], hold[1], times, poses)
                status, why = gate.update(float(d.time), legs.imu)
                if status != 'wait':
                    break
        if skip_gate:
            info['gate'] = dict(status='skipped (diagnostic lead_end)', reason='gate not used', wait_s=None)
        else:
            info['gate'] = dict(status=status, reason=why, wait_s=round(float(d.time) - t_gate, 3),
                                rule=gate.rule)
        if status == 'ready' and (SETTLE_WAIT if settle_wait is None else settle_wait):
            # settle wait (flag): keep the SONIC stand until the yaw rate is low, then take the measured base
            sw = SettleWait()
            t_sw = float(d.time)
            while sw.update(float(d.time), _unwrapped_yaw(legs)) == 'wait':
                bench.run('stand', CHUNK_S, hold[0], hold[1], times, poses)
            info['settle_wait'] = dict(status=sw.status, rate_deg_s=None if sw.rate is None else round(sw.rate, 3),
                                       wait_s=round(float(d.time) - t_sw, 3))
        info['wait_s'] = round(float(d.time) - t0, 3)
        if status == 'ready':
            q = d.qpos[7:50].copy()
            base = tplace.measured_base_estimate(root, legs.imu, q, rng, lat, heading)
            info['measured_base'] = [float(v) for v in base]
            # sensor snapshot at the measured base: the base-compensation plan time (same tick as the plan base)
            info['base_snapshot'] = dict(t=float(d.time), quat=[float(v) for v in legs.imu],
                                         odo=[float(v) for v in np.asarray(legs.nav.skill.p, float)[:2]])   # plain lists (JSON)
            iroll, ipitch = tplace.imu_roll_pitch(legs.imu)
            info['at_plan'] = dict(z_est_mm=round(1e3 * float(base[2]), 2), z_truth_mm=round(1e3 * float(d.qpos[2]), 2),
                                   roll_est_deg=round(float(np.degrees(iroll)), 3),
                                   roll_truth_deg=round(float(np.degrees(tplace.imu_roll_pitch(d.qpos[3:7])[0])), 3),
                                   pitch_est_deg=round(float(np.degrees(ipitch)), 3),
                                   pitch_truth_deg=round(float(np.degrees(tplace.imu_roll_pitch(d.qpos[3:7])[1])), 3))
            if mode == 'hold' and hold_at == 'gate':
                legs.switch_to_hold(d)
                info['hold_start_t'] = round(float(d.time), 4)
                info['hold_at'] = 'gate ready'
        else:
            info['failed'] = 'level gate: ' + str(why)
        return info

    return stand


def _wrap(deg):
    """Angle difference in degrees wrapped to [-180, 180)."""
    return (np.asarray(deg, float) + 180.) % 360. - 180.


FALL_PITCH_DEG = 20.
FALL_ROLL_DEG = 20.
FALL_Z_M = 0.6


def summarise(info, t_insert):
    """JSON-able stand record. Truth summaries are evaluation only; the policy side used the IMU and encoders."""
    legs = info.pop('legs')
    tr = np.array([r[:9] for r in legs.trace], float) if legs.trace else np.zeros((0, 9))   # numeric columns only
    out = {k: v for k, v in info.items()}
    out['stand_fail'] = legs.fail
    out['t_insert_start'] = None if t_insert is None else round(float(t_insert), 4)
    if len(tr):
        fell = (np.abs(tr[:, 2]) > FALL_PITCH_DEG) | (np.abs(tr[:, 3]) > FALL_ROLL_DEG) | (tr[:, 1] < FALL_Z_M)
        out['fall_t'] = None if not fell.any() else round(float(tr[np.argmax(fell), 0]), 3)
        out['truth_pelvis_all'] = dict(z_mm=[round(1e3 * tr[:, 1].min(), 2), round(1e3 * tr[:, 1].max(), 2)],
                                       pitch_deg=[round(tr[:, 2].min(), 3), round(tr[:, 2].max(), 3)],
                                       roll_deg=[round(tr[:, 3].min(), 3), round(tr[:, 3].max(), 3)])
        seg = tr[tr[:, 0] >= (t_insert if t_insert is not None else np.inf)]
        if len(seg):
            s0 = seg[0]
            out['insert_window'] = dict(
                t_range_s=[round(float(seg[0, 0]), 3), round(float(seg[-1, 0]), 3)],
                z_mm=[round(1e3 * seg[:, 1].min(), 2), round(1e3 * seg[:, 1].max(), 2)],
                pitch_deg=[round(seg[:, 2].min(), 3), round(seg[:, 2].max(), 3), round(float(seg[:, 2].mean()), 3)],
                roll_deg=[round(seg[:, 3].min(), 3), round(seg[:, 3].max(), 3), round(float(seg[:, 3].mean()), 3)],
                base_drift_from_insert_start=dict(   # the insert's own drift (base pose relative to the insert start)
                    x_mm_max=round(1e3 * float(np.abs(seg[:, 4] - s0[4]).max()), 2),
                    y_mm_max=round(1e3 * float(np.abs(seg[:, 5] - s0[5]).max()), 2),
                    yaw_deg_max=round(float(np.abs(_wrap(seg[:, 6] - s0[6])).max()), 3)),
                fall_in_window=bool(fell[tr[:, 0] >= s0[0]].any()))
        pre = tr[tr[:, 0] < (t_insert if t_insert is not None else np.inf)]
        if len(pre):
            out['stand_drift_from_start'] = dict(x_mm=round(1e3 * float(np.abs(pre[:, 4] - pre[0, 4]).max()), 2),
                                                 y_mm=round(1e3 * float(np.abs(pre[:, 5] - pre[0, 5]).max()), 2),
                                                 yaw_deg=round(float(np.abs(_wrap(pre[:, 6] - pre[0, 6])).max()), 3))
        out['imu_minus_truth_deg_max'] = round(float(np.abs(tr[:, 7] - tr[:, 2]).max()), 3)
        out['trace_every_10ms'] = legs.trace
    return out


def load_record_state(record_dir, t_s):
    """Full simulator state (260 qpos) of a loaded development record at t_s (trajectory.npz, nearest sample).
    DEVELOPMENT: used to start the bench from the recorded carry posture with the part in hand."""
    traj = np.load(str(record_dir) + '/trajectory.npz')
    i = int(np.argmin(np.abs(traj['time'] - float(t_s))))
    return dict(qpos=np.asarray(traj['qpos'][i], float), t_s=float(traj['time'][i]), phase=str(traj['phase'][i]))


def make_sonic_only_fn(root, weights, draw_base, only_s, arm='insert', state=None, warm=None):
    """stand_fn for the gate-off stand test: SONIC legs for only_s seconds, no gate, no insert.
    arm 'carry': the bench starts from the recorded full state (state['qpos']) with the arm and waist PD targets at that
    posture (feedforward from inverse dynamics at the state). arm 'insert': the bench's insert hold posture (hold_a) and the
    warm legs from the caller's warm start. The IMU seed is the state's pelvis attitude for 'carry' (a stand-in), else the
    warm / draw seed as in make_stand_fn."""
    import mujoco as _mj
    draw_base = np.asarray(draw_base, float)
    rng = -float(draw_base[0])                                   # STAND-IN: range from the draw's planner base
    lat = float(draw_base[1])

    def stand(bench, hold_a, hold_f, times, poses):
        d = bench.d
        t0 = float(d.time)
        if arm == 'carry':
            d.qpos[:] = state['qpos']
            d.qvel[:] = 0.
            _mj.mj_forward(bench.m, d)
            seed = np.asarray(state['qpos'][3:7], float)         # STAND-IN: pelvis attitude at the recorded state
            qact = np.asarray(state['qpos'][7:50], float)[bench.order]
            dd = _mj.MjData(bench.m)
            dd.qpos[:] = state['qpos']
            dd.qvel[:] = 0.
            dd.qacc[:] = 0.
            _mj.mj_inverse(bench.m, dd)
            ff = np.array([dd.qfrc_inverse[bench.m.jnt_dofadr[bench.m.actuator_trnid[i, 0]]] for i in range(bench.m.nu)], float)
            hold_a, hold_f = qact[None], ff[None]
        else:
            seed = tilt_base(draw_base, 0., warm['pitch_deg'], warm['roll_deg'])[3:7] if warm is not None else draw_base[3:7]
        legs = StandLegs(root, weights, seed, rng, lat, d.qpos[7:50].copy(), only_s + 2., bench.m, bench.order, t0, ref='hold')
        bench.stand = legs
        bench.run('stand', only_s, np.repeat(hold_a, 2, 0), np.repeat(hold_f, 2, 0), times, poses)
        info = dict(mode='sonic_only', arm=arm, only_s=only_s, warm=warm is not None, pre_s=0., lead_s=0.,
                    plan_s=only_s + 2., sonic_ref=STAND_REF, draw_base=[round(float(v), 5) for v in draw_base],
                    stand_in=dict(range_m=round(rng, 5), lateral_m=round(lat, 5), imu_seed='record pelvis attitude' if arm == 'carry'
                                  else ('warm' if warm is not None else 'draw')),
                    legs=legs, gate=dict(status='skipped (gate off, fixed stand)', reason=None, wait_s=None),
                    measured_base=None, failed=None, wait_s=round(float(d.time) - t0, 3),
                    hold=(np.asarray(hold_a, float).copy(), np.asarray(hold_f, float).copy()))
        return info
    return stand
