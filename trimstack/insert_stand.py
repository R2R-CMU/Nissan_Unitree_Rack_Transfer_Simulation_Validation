"""DEVELOPMENT stand arm for the insert bench (insert_bench --stand nominal|gate). Development only; gate pending.

The legs run the transfer's own navigation stand (carry.TransferMission, stage 'stand_test', one fresh skill, zero
velocity command) on sensor inputs only, built the way engine.py builds them: joints qpos[7:50], joint rates qvel[6:49],
pelvis IMU gyro and accelerometer sensors. The arms and hand stay on the planner's PD law. Truth pelvis pose is logged
for evaluation only and never enters the policy-side estimates.

Stand-ins (labelled; identical in both arms, so only z, roll and pitch of the planner base differ):
  STAND-IN 1: the navigation seed range, lateral and yaw are the draw's planner base x, y and yaw (the nominal dock
              fit), not the head-depth fit. The bench has no head camera.
  STAND-IN 2: the integrated IMU and navigation seed attitude is the draw's planner base attitude (nominal dock, with the
              draw yaw), not a measured start. It never reads the executed (truth) base.
"""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

from . import transfer_place as tplace
from .insert_bench import DT
from .unloaded import sonic

CHUNK_S = 0.1          # gate sampling: one IMU sample per chunk of the bench run (10 Hz; the gate window is 1 s)


class StandLegs:
    """Leg torques from the transfer's navigation stand. Called once per 1 kHz bench tick (insert_bench.Bench.run)."""

    def __init__(self, root, weights, seed_quat, rng, lat, joints, plan_s, m, t0):
        from .carry import TransferMission
        self.nav = TransferMission(root, weights, dest_slot='D01')
        self.nav._new_skill(np.asarray(seed_quat, float), -float(rng), float(lat), float(rng), 0., joints)
        self.nav.plan = [('stand', float(plan_s))]
        self.nav.stage = 'stand_test'
        self.m = m
        self.ids = np.array([int(m.actuator(n).id) for n in sonic.NAMES[:12]])
        self.imu = np.asarray(seed_quat, float).copy()      # policy-side IMU attitude (integrated from the gyro sensor)
        self.t0 = float(t0)
        self.trace = []                                      # [t, z, pitch, roll, x, y, yaw, imu_pitch, imu_roll] (truth; evaluation only)
        self.fail = None
        self.k = 0

    def legs(self, d):
        t = float(d.time)
        joints = d.qpos[7:50].copy()
        rates = d.qvel[6:49].copy()
        gyro = d.sensor('imu-pelvis-angular-velocity').data.copy()
        accel = d.sensor('imu-pelvis-linear-acceleration').data.copy()
        mj.mju_quatIntegrate(self.imu, gyro, DT)
        tau, status = self.nav.step(t, joints, rates, gyro, accel, None, None)
        if self.fail is None and (self.nav.stage != 'stand_test' or status.get('fail')):
            self.fail = dict(t=round(t, 3), stage=self.nav.stage, reason=str(status.get('reason', '')))
        self.k += 1
        if self.k % 10 == 0:
            q = d.qpos[3:7].copy()                           # pelvis truth (wxyz)
            roll, pitch = tplace.imu_roll_pitch(q)
            yaw = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler('ZYX')[0]
            iroll, ipitch = tplace.imu_roll_pitch(self.imu)
            self.trace.append([round(t, 4), round(float(d.qpos[2]), 5), round(float(np.degrees(pitch)), 3),
                               round(float(np.degrees(roll)), 3), round(float(d.qpos[0]), 5), round(float(d.qpos[1]), 5),
                               round(float(np.degrees(yaw)), 3), round(float(np.degrees(ipitch)), 3),
                               round(float(np.degrees(iroll)), 3)])
        return np.asarray(tau, float)[self.ids]


def make_stand_fn(root, weights, draw_base, mode, pre_s, plan_s):
    """stand_fn(bench, hold_a, hold_f, times, poses) for insert_bench.run_variant. mode: 'nominal' (fixed stand of pre_s,
    nominal planner base) or 'gate' (stand until the level gate is ready or times out, then the measured base)."""
    draw_base = np.asarray(draw_base, float)
    rng = -float(draw_base[0])                                   # STAND-IN 1: range from the draw's planner base
    lat = float(draw_base[1])
    heading = Rotation.from_quat([draw_base[4], draw_base[5], draw_base[6], draw_base[3]]).as_euler('ZYX')[0]

    def stand(bench, hold_a, hold_f, times, poses):
        d = bench.d
        t0 = float(d.time)
        legs = StandLegs(root, weights, draw_base[3:7], rng, lat, d.qpos[7:50].copy(), plan_s, bench.m, t0)
        bench.stand = legs
        info = dict(mode=mode, pre_s=pre_s, plan_s=plan_s, draw_base=[round(float(v), 5) for v in draw_base],
                    stand_in=dict(range_m=round(rng, 5), lateral_m=round(lat, 5), yaw_deg=round(float(np.degrees(heading)), 4),
                                  imu_seed='draw planner base attitude (nominal dock)', fit='draw planner base (no head fit in the bench)'),
                    legs=legs, measured_base=None, failed=None)
        hold = (np.repeat(hold_a, 2, 0), np.repeat(hold_f, 2, 0))
        if mode == 'nominal':
            bench.run('stand', pre_s, hold[0], hold[1], times, poses)
            info.update(gate=None, wait_s=round(float(d.time) - t0, 3))
            return info
        gate = tplace.LevelGate(t0)
        status, why = 'wait', None
        while True:
            bench.run('stand', CHUNK_S, hold[0], hold[1], times, poses)
            status, why = gate.update(float(d.time), legs.imu)
            if status != 'wait':
                break
        info['gate'] = dict(status=status, reason=why, wait_s=round(float(d.time) - t0, 3))
        info['wait_s'] = info['gate']['wait_s']
        if status == 'ready':
            q = d.qpos[7:50].copy()
            base = tplace.measured_base_estimate(root, legs.imu, q, rng, lat, heading)
            info['measured_base'] = [float(v) for v in base]
            iroll, ipitch = tplace.imu_roll_pitch(legs.imu)
            info['at_plan'] = dict(z_est_mm=round(1e3 * float(base[2]), 2), z_truth_mm=round(1e3 * float(d.qpos[2]), 2),
                                   roll_est_deg=round(float(np.degrees(iroll)), 3), roll_truth_deg=round(float(np.degrees(
                                       tplace.imu_roll_pitch(d.qpos[3:7])[0])), 3),
                                   pitch_est_deg=round(float(np.degrees(ipitch)), 3), pitch_truth_deg=round(float(np.degrees(
                                       tplace.imu_roll_pitch(d.qpos[3:7])[1])), 3))
        else:
            info['failed'] = 'level gate: ' + str(why)
        return info

    return stand


def summarise(info, t_insert):
    """JSON-able stand record. Truth summaries are evaluation only; the policy side used the IMU and encoders."""
    legs = info.pop('legs')
    tr = np.asarray(legs.trace, float) if legs.trace else np.zeros((0, 9))
    out = {k: v for k, v in info.items()}
    out['stand_fail'] = legs.fail
    out['t_insert_start'] = None if t_insert is None else round(float(t_insert), 4)
    if len(tr):
        x0, y0, yaw0 = tr[0, 4], tr[0, 5], tr[0, 6]
        seg = tr[tr[:, 0] >= (t_insert if t_insert is not None else 0.)]
        out['truth_pelvis_all'] = dict(z_mm=[round(1e3 * tr[:, 1].min(), 2), round(1e3 * tr[:, 1].max(), 2)],
                                       pitch_deg=[round(tr[:, 2].min(), 3), round(tr[:, 2].max(), 3)],
                                       roll_deg=[round(tr[:, 3].min(), 3), round(tr[:, 3].max(), 3)])
        if len(seg):
            out['truth_pelvis_insert'] = dict(
                z_mm=[round(1e3 * seg[:, 1].min(), 2), round(1e3 * seg[:, 1].max(), 2)],
                pitch_deg=[round(seg[:, 2].min(), 3), round(seg[:, 2].max(), 3), round(float(seg[:, 2].mean()), 3)],
                roll_deg=[round(seg[:, 3].min(), 3), round(seg[:, 3].max(), 3), round(float(seg[:, 3].mean()), 3)],
                drift_xy_yaw_max=dict(x_mm=round(1e3 * float(np.abs(seg[:, 4] - x0).max()), 2),
                                      y_mm=round(1e3 * float(np.abs(seg[:, 5] - y0).max()), 2),
                                      yaw_deg=round(float(np.abs(seg[:, 6] - yaw0).max()), 3)))
        out['imu_minus_truth_deg_max'] = round(float(np.abs(tr[:, 7] - tr[:, 2]).max()), 3)
        out['trace_every_10ms'] = legs.trace
    return out
