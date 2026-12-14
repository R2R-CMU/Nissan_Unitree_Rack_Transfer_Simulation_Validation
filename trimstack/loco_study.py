"""Development harness for locomotion characterization and skill tests. Simulation only.

The controller subprocess (trimstack.locomotion.LocoSkill) receives joint encoders,
joint rates and pelvis IMU blocks, and nothing else. Truth (base pose, contacts,
external load) is read only here, for scoring, after each block is returned.

Scenario families:
  raw:<name>      constant body twist from a sensor-only schedule (characterization)
  skill:<name>    a LocoSkill primitive started at onset
Dev-only load (never on a policy path): --load N applies N newtons of +x world force
at the right wrist body in the plant. Every record carries the load value.

Run: python -m trimstack.loco_study --out DIR --cond NAME --seed K [--load N]
"""
import argparse
import json
import multiprocessing as mp
from pathlib import Path

import mujoco as mj
import numpy as np

from .unloaded import sonic
from .locomotion import LocoSkill

ROOT_START = np.array([-1.65, .62, .765])
DURATION = 8.0
TURN_DURATION = 14.0  # a saturated turn runs at about 0.29 rad/s
CONTROL = .02
ONSET = (.5, .75)  # seed-dependent command onset, s

RAW = {
    'stand': None,
    'fwd_+0.20': ('const', (.20, 0., 0.), 3.0),
    'back_0.05': ('const', (-.05, 0., 0.), 3.0),
    'back_0.10': ('const', (-.10, 0., 0.), 3.0),
    'back_0.15': ('const', (-.15, 0., 0.), 3.0),
    'back_0.20': ('const', (-.20, 0., 0.), 3.0),
    'lat_+0.10': ('const', (0., .10, 0.), 3.0),
    'lat_-0.10': ('const', (0., -.10, 0.), 3.0),
    'yaw_+0.30': ('const', (0., 0., .30), 3.0),
    'yaw_-0.30': ('const', (0., 0., -.30), 3.0),
    'turn_+90': ('turn', np.pi / 2, 9.0),
    'turn_+180': ('turn', np.pi, 12.0),
}
SKILL = {
    'skill_step_back_0.07': ('step_back', .07),
    'skill_step_back_0.26': ('step_back', .26),
    'skill_turn_+90': ('turn', np.pi / 2),
    'skill_turn_+180': ('turn', np.pi),
    'skill_walk_to_0.30': ('walk', (.30, 0.)),
}


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _ground(m, d, feet, floor):
    g = np.zeros(2, bool)
    for a, b in d.contact.geom:
        if floor in (a, b):
            other = b if a == floor else a
            body = m.geom_bodyid[other]
            if body in feet:
                g[feet.index(body)] = True
    return g


def _worker(pipe, root, weights, cond, onset, seed):
    skill = LocoSkill(root, weights)
    spec = RAW.get(cond) if cond in RAW else None
    job = SKILL.get(cond) if cond in SKILL else None
    started = False
    held = [None]     # heading captured at the first command block
    target = [None]   # absolute heading goal for in-place turns
    # Gains are set by the controller (leg gains come from the SONIC wrapper), as in unloaded.py.
    pipe.send((skill.job.kp.copy(), skill.job.kd.copy()))
    try:
        while True:
            packet = pipe.recv()
            if packet is None:
                break
            joints, rates, gyro, accel, t_end = packet
            if spec is not None and spec[0] == 'const':
                def ov(h, tt, spec=spec, held=held):
                    if tt < onset or tt >= onset + spec[2]:
                        return np.zeros(3)
                    if held[0] is None:
                        held[0] = h
                    cmd = np.array(spec[1], float)
                    if cmd[2] == 0.:
                        # Heading hold from the gyro-integrated attitude, for translation tests only.
                        cmd[2] = np.clip(-1.2 * _wrap(h - held[0]), -.32, .32)
                    return cmd
                targetq, twist, heading, mode, fallen = skill.block(joints, rates, gyro, accel, t_end, override=ov)
            elif spec is not None and spec[0] == 'turn':
                def ov(h, tt, spec=spec, target=target):
                    if tt < onset:
                        return np.zeros(3)
                    if target[0] is None:
                        target[0] = [h, 0.]  # previous heading and unwrapped accumulator
                    target[0][1] += _wrap(h - target[0][0])
                    target[0][0] = h
                    err = spec[1] - target[0][1]
                    if abs(err) < .03 or tt > onset + spec[2]:
                        return np.zeros(3)
                    return np.array([0., 0., np.clip(1.1 * err, -.42, .42)])
                targetq, twist, heading, mode, fallen = skill.block(joints, rates, gyro, accel, t_end, override=ov)
            elif job is not None:
                if not started and t_end >= onset:
                    started = True
                    if job[0] == 'step_back':
                        skill.step_back(job[1])
                    elif job[0] == 'turn':
                        skill.turn_in_place(job[1])
                    else:
                        skill.walk_to(*job[1])
                targetq, twist, heading, mode, fallen = skill.block(joints, rates, gyro, accel, t_end)
            else:
                targetq, twist, heading, mode, fallen = skill.block(joints, rates, gyro, accel, t_end, override=lambda h, tt: np.zeros(3))
            pipe.send((targetq, twist, heading, mode, bool(fallen), skill.p.copy(), skill.stance))
        pipe.send(dict(result=skill.result, events=skill.events, sonic_calls=skill.network.tracker.calls))
    finally:
        pipe.close()


def run(out, cond, seed, load=0.):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    root = Path(__import__('os').environ['TRIM_ROOT'])
    weights = __import__('os').environ['TRIM_MODELS']
    rng = np.random.default_rng(seed)
    onset = float(rng.uniform(*ONSET))
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    d = mj.MjData(m)
    assert np.isclose(m.opt.timestep, .001) and m.nu == 43
    d.qpos[[m.joint(n).qposadr[0] for n in sonic.NAMES]] = sonic.HOME
    yaw0 = rng.uniform(-.03, .03)
    d.qpos[:2] = ROOT_START[:2] + rng.uniform(-.03, .03, 2)
    d.qpos[2] = ROOT_START[2]
    d.qpos[3:7] = [np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)]
    mj.mj_forward(m, d)
    feet = [m.body(s + '_ankle_roll_link').id for s in ('left', 'right')]
    floor = m.geom('floor').id
    hand = m.body('right_wrist_yaw_link').id
    pelvis = m.body('pelvis').id
    qa = m.jnt_qposadr[m.actuator_trnid[:, 0]]
    va = m.jnt_dofadr[m.actuator_trnid[:, 0]]
    lim = m.jnt_actfrcrange[m.actuator_trnid[:, 0]]
    parent, child = mp.get_context('spawn').Pipe()
    p = mp.get_context('spawn').Process(target=_worker, args=(child, root, weights, cond, onset, seed))
    p.start()
    child.close()
    kp, kd = parent.recv()
    count = 20
    gyro_hist = np.zeros((count, 3)); accel_hist = np.zeros((count, 3))
    trace = []
    targetq = np.zeros(43)
    targetq[[m.actuator(n).id for n in sonic.NAMES]] = sonic.HOME
    is_turn = (cond in RAW and RAW[cond] and RAW[cond][0] == 'turn') or (cond in SKILL and SKILL[cond][0] == 'turn')
    duration = (20.0 if (cond in SKILL and is_turn) else TURN_DURATION) if is_turn else DURATION
    for i in range(round(duration / CONTROL)):
        t_end = round((i + 1) * CONTROL, 6)
        joints = d.qpos[7:50].copy()
        rates = d.qvel[6:49].copy()
        parent.send((joints, rates, gyro_hist.copy(), accel_hist.copy(), t_end))
        targetq, twist, heading, mode, fallen, odo, stance = parent.recv()
        ground = _ground(m, d, feet, floor)
        fell = bool(d.qpos[2] < .55 or np.degrees(np.arccos(np.clip(sonic.rotation(d.qpos[3:7])[2, 2], -1, 1))) > 25)
        trace.append(dict(t=round(i * CONTROL, 3), base=d.qpos[:3].tolist(), quat=d.qpos[3:7].tolist(),
                          twist=twist.tolist(), heading=float(heading), mode=mode,
                          ground=ground.tolist(), fell=fell,
                          hand=d.xpos[hand].tolist(), pelvis_R=d.xmat[pelvis].tolist(),
                          feet=d.xpos[feet].tolist(), fallen_sensor=fallen, odo=odo.tolist(), stance=int(stance)))
        d.xfrc_applied[:] = 0.
        if load and t_end >= onset:
            d.xfrc_applied[hand, :3] = [load, 0., 0.]
        for j in range(count):
            d.ctrl[:] = np.clip(kp * (targetq - d.qpos[qa]) - kd * d.qvel[va], lim[:, 0], lim[:, 1])
            mj.mj_step(m, d)
            gyro_hist[j] = d.sensor('imu-pelvis-angular-velocity').data
            accel_hist[j] = d.sensor('imu-pelvis-linear-acceleration').data
    parent.send(None)
    tail = parent.recv()
    parent.close()
    p.join(timeout=5)
    if p.exitcode not in (0, None):
        raise RuntimeError('controller failure')
    tr = trace
    base = np.array([x['base'] for x in tr])
    # Scoring uses plant truth (pelvis quaternion); the controller estimate is kept separately.
    head = np.unwrap(np.array([np.arctan2(sonic.rotation(np.array(x['quat']))[1, 0], sonic.rotation(np.array(x['quat']))[0, 0]) for x in tr]))
    head_est = np.unwrap(np.array([x['heading'] for x in tr]))
    fwd = np.array([[np.cos(h), np.sin(h)] for h in head])
    vel = np.gradient(base[:, :2], CONTROL, axis=0)
    body_v = np.stack([np.sum(vel * fwd, 1), np.sum(vel * np.stack([-fwd[:, 1], fwd[:, 0]], 1), 1)], 1)
    wz = np.gradient(head, CONTROL)
    t = np.array([x['t'] for x in tr])
    act = (t >= onset) & (t < onset + (RAW[cond][2] if cond in RAW and RAW[cond] and RAW[cond][0] != 'turn' else 4.0))
    fell = any(x['fell'] for x in tr)
    fellen_sensor = any(x['fallen_sensor'] for x in tr)
    slip = []
    for k in range(1, len(tr)):
        for si in range(2):
            if tr[k]['ground'][si] and tr[k - 1]['ground'][si] and act[k]:
                f0 = np.array(tr[k - 1]['feet'][si]); f1 = np.array(tr[k]['feet'][si])
                slip.append(float(np.linalg.norm((f1 - f0)[:2]) / CONTROL))
    hand_rel = np.array([np.array(x['hand']) - np.array(x['base']) for x in tr])
    rel_pelvis = np.array([np.array(x['pelvis_R']).reshape(3, 3).T @ (np.array(x['hand']) - np.array(x['base']))
                           for x in tr])
    drift = float(np.linalg.norm(rel_pelvis - rel_pelvis[0], axis=1)[act].max()) if act.any() else float('nan')
    report = dict(cond=cond, seed=seed, load_N=load, onset_s=onset, dev_only_load=bool(load),
                  fell=bool(fell), fallen_sensor_flag=bool(fellen_sensor),
                  achieved_body_vx_mean=float(body_v[act, 0].mean()) if act.any() else None,
                  achieved_body_vy_mean=float(body_v[act, 1].mean()) if act.any() else None,
                  achieved_wz_mean=float(wz[act].mean()) if act.any() else None,
                  final_yaw_change_rad=float(head[-1]-head[0]),
                  final_yaw_estimate_rad=float(head_est[-1]-head_est[0]),
                  final_yaw_error_rad=float((head_est[-1]-head_est[0])-(head[-1]-head[0])),
                  displacement_m=float(np.linalg.norm(base[-1, :2] - base[0, :2])),
                  stance_slip_mps_median=float(np.median(slip)) if slip else None,
                  stance_slip_mps_p95=float(np.percentile(slip, 95)) if slip else None,
                  hand_pelvis_drift_mm=drift * 1000 if drift == drift else None,
                  min_pelvis_z=float(base[:, 2].min()), controller=tail)
    tilt = np.degrees(np.arccos(np.clip([sonic.rotation(np.array(x['quat']))[2, 2] for x in tr], -1, 1)))
    report['peak_tilt_deg'] = float(tilt.max())
    report['base_t_end_m'] = base[-1].tolist()
    odo = np.array([x['odo'] for x in tr])
    report['odometry_end_m'] = odo[-1].tolist()
    report['odometry_error_end_m'] = (odo[-1] - (base[-1, :2] - base[0, :2])).tolist()
    report['odometry_error_max_m'] = float(np.linalg.norm(odo - (base[:, :2] - base[0, :2]), axis=1).max())
    np.savez_compressed(out / 'trace.npz', base=base, body_v=body_v, heading=head, twist=np.array([x['twist'] for x in tr]),
                        mode=np.array([x['mode'] for x in tr]), fell=np.array([x['fell'] for x in tr]),
                        odo=np.array([x['odo'] for x in tr]), stance=np.array([x['stance'] for x in tr]),
                        ground=np.array([x['ground'] for x in tr]), feet=np.array([x['feet'] for x in tr]))
    (out / 'result.json').write_text(json.dumps(report, indent=2, allow_nan=False, default=str) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('controller',)}, default=str), flush=True)
    return report


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--cond', required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--load', type=float, default=0.)
    a = ap.parse_args()
    run(a.out, a.cond, a.seed, a.load)
