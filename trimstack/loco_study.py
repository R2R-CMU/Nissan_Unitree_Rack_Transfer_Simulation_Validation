"""Development harness for locomotion characterization and skill tests. Simulation only.

The controller subprocess (trimstack.locomotion.LocoSkill) receives joint encoders,
joint rates, pelvis IMU blocks and, for visual primitives, head depth frames. It receives
nothing else. Truth (base pose, contacts, external load, requested-speed overrides) is used
here, for scoring only, and is never sent to the controller.

Scenario families:
  raw:<name>      constant body twist from a sensor-only schedule (characterization)
  dbx:<name>      raw twist with a dev-only override of the wrapper's requested speed
  skill:<name>    a LocoSkill primitive started at onset (odometry-stopped)
  vis:<name>      step_back stopped on head-depth rack-front distance, from the S13 dock stance
The controller also receives dock_range (the nominal S13 stand-off, -x of observe_qpos) for vis
primitives. It is the requested dock geometry, not a plant pose.
Dev-only load (never on a policy path): --load N applies N newtons of +x world force
at the right wrist body in the plant. Every record carries the load value.

Run: python -m trimstack.loco_study --out DIR --cond NAME --seed K [--load N]
"""
import argparse
import json
import multiprocessing as mp
import os
from pathlib import Path

import mujoco as mj
import numpy as np

from .unloaded import sonic
from .locomotion import LocoSkill

ROOT_START = np.array([-1.65, .62, .765])
DURATION = 8.0
TURN_DURATION = 14.0   # a saturated raw turn runs at about 0.29 rad/s
VIS_DURATION = 10.0
CMD_CURVE_S = 3.0      # dev/nav3: window for cmd:vx,vy,wz step-table conditions
YAW_CURVE_S = 3.0      # phase 4: constant yaw-rate command length for yawrate:<rad_per_s> conditions (empty floor)
CONTROL = .02
DEPTH_EVERY = 5        # head depth every 100 ms, as in the engine walk
ONSET = (.5, .75)

RAW = {
    'stand': None,
    'fwd_+0.20': ('const', (.20, 0., 0.), 3.0),
    'fwd_+0.10': ('const', (.10, 0., 0.), 3.0),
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
DBX = {'dbx_back0.10_req0.20': (('const', (-.10, 0., 0.), 3.0), .20),
       'dbx_fwd0.10_req0.10': (('const', (.10, 0., 0.), 3.0), None),
       'dbx_fwd0.10_req0.20': (('const', (.10, 0., 0.), 3.0), .20),
       'dbx_back0.05_req0.20': (('const', (-.05, 0., 0.), 3.0), .20)}
SKILL = {
    'skill_step_back_0.07': ('step_back', .07),
    'skill_step_back_0.26': ('step_back', .26),
    'skill_turn_+90': ('turn', np.pi / 2),
    'skill_turn_+180': ('turn', np.pi),
    'skill_walk_to_0.30': ('walk', (.30, 0.)),
}
VIS = {
    'vis_step_back_0.07': ('vis', .07),
    'vis_step_back_0.26': ('vis', .26),
}


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _yaw(quat):
    R = sonic.rotation(np.asarray(quat))
    return float(np.arctan2(R[1, 0], R[0, 0]))


def _ground(m, d, feet, floor):
    g = np.zeros(2, bool)
    for a, b in d.contact.geom:
        if floor in (a, b):
            other = b if a == floor else a
            body = m.geom_bodyid[other]
            if body in feet:
                g[feet.index(body)] = True
    return g


def _worker(pipe, root, weights, cond, onset, dock_range):
    skill = LocoSkill(root, weights)
    if cond in DBX and DBX[cond][1] is not None:
        orig = skill.network.motion_request
        req = DBX[cond][1]

        def patched(twist, speed, yaw):
            mode, requested, face = orig(twist, speed, yaw)
            return mode, (req if mode else requested), face
        skill.network.motion_request = patched
    spec = RAW.get(cond) if cond in RAW else (DBX[cond][0] if cond in DBX else None)
    if cond.startswith('yawrate:'):
        spec = ('const', (0., 0., float(cond.split(':')[1])), YAW_CURVE_S)
    if cond.startswith('walk:'):        # straight walk at vx for the run, no heading hold (yaw-drift measurement)
        spec = ('const', (float(cond[5:]), 0., 0.), 10.0, 'free')   # runs cut at DURATION (8 s); the default scene keeps the racks
    if cond.startswith('cmd:'):         # dev/nav3 step table: cmd:vx,vy,wz (body-frame command, 3 s from onset)
        spec = ('const', tuple(float(v) for v in cond[4:].split(',')), CMD_CURVE_S)
    if cond.startswith('burst:'):        # lateral burst model: burst:<vy>:<dur_s>, then zero command to the end of the run
        _vy, _dur = (float(v) for v in cond[6:].split(':'))
        spec = ('const', (0., _vy, 0.), _dur)
    if cond.startswith('hwalk:'):        # heading-offset walk (P1 probe): hwalk:<theta_deg>:<vx>:<walk_s>; turn to the offset, hold it, walk forward
        _th, _vx, _tw = (float(v) for v in cond[6:].split(':'))
        spec = ('hwalk', np.deg2rad(_th), _vx, _tw)
    if cond.startswith('xburst:'):       # forward/backward burst: xburst:<vx>:<dur_s>, then zero command to the end of the run
        _vx, _dur = (float(v) for v in cond[7:].split(':'))
        spec = ('const', (_vx, 0., 0.), _dur)
    job = SKILL.get(cond) if cond in SKILL else (VIS.get(cond) if cond in VIS else None)
    if cond.startswith('skillturn:'):      # phase 4: the mission's own turn_in_place primitive, signed angle in degrees
        job = ('turn', np.deg2rad(float(cond.split(':')[1])))
    started = False
    armed = [False]
    held = [None]     # heading captured at the first command block
    target = [None]   # [previous heading, unwrapped accumulator] for raw turns
    # Gains are set by the controller (leg gains come from the SONIC wrapper), as in unloaded.py.
    pipe.send((skill.job.kp.copy(), skill.job.kd.copy()))
    try:
        while True:
            packet = pipe.recv()
            if packet is None:
                break
            joints, rates, gyro, accel, t_end, depth = packet
            if spec is not None and spec[0] == 'hwalk':
                def ov(h, tt, spec=spec, held=held, target=target):
                    if tt < onset:
                        return np.zeros(3)
                    if held[0] is None:
                        held[0] = h
                        target[0] = [h + spec[1], None]     # target heading; walk start time
                    tgt = target[0][0]
                    err = _wrap(tgt - h)
                    if target[0][1] is None:
                        if abs(err) > .03 and tt < onset + 8.:
                            return np.array([0., 0., np.clip(1.1 * err, -.42, .42)])   # turn to the offset
                        target[0][1] = tt                                              # heading reached: walk
                    if tt - target[0][1] >= spec[3]:
                        return np.zeros(3)
                    return np.array([spec[2], 0., np.clip(-1.2 * _wrap(h - tgt), -.32, .32)])   # hold heading, walk forward
                out = skill.block(joints, rates, gyro, accel, t_end, override=ov)
            elif spec is not None and spec[0] == 'const':
                def ov(h, tt, spec=spec, held=held):
                    if tt < onset or tt >= onset + spec[2]:
                        return np.zeros(3)
                    if held[0] is None:
                        held[0] = h
                    cmd = np.array(spec[1], float)
                    if cmd[2] == 0. and not (len(spec) > 3 and spec[3] == 'free'):
                        cmd[2] = np.clip(-1.2 * _wrap(h - held[0]), -.32, .32)   # translation tests only
                    return cmd
                out = skill.block(joints, rates, gyro, accel, t_end, override=ov)
            elif spec is not None and spec[0] == 'turn':
                def ov(h, tt, spec=spec, target=target):
                    if tt < onset:
                        return np.zeros(3)
                    if target[0] is None:
                        target[0] = [h, 0.]
                    target[0][1] += _wrap(h - target[0][0])
                    target[0][0] = h
                    err = spec[1] - target[0][1]
                    if abs(err) < .03 or tt > onset + spec[2]:
                        return np.zeros(3)
                    return np.array([0., 0., np.clip(1.1 * err, -.42, .42)])
                out = skill.block(joints, rates, gyro, accel, t_end, override=ov)
            elif job is not None and job[0] == 'vis' and not started and t_end < onset:
                out = skill.block(joints, rates, gyro, accel, t_end)
                if not armed[0]:          # capture the arm posture once, from the first encoder block
                    skill.hold_arms()
                    armed[0] = True
            elif job is not None and not started and t_end >= onset:
                started = True
                if job[0] == 'step_back':
                    skill.step_back(job[1])
                elif job[0] == 'vis':
                    skill.step_back_visual(job[1], dock_range)
                elif job[0] == 'turn':
                    skill.turn_in_place(job[1])
                else:
                    skill.walk_to(*job[1])
                out = skill.block(joints, rates, gyro, accel, t_end, depth=depth)
            elif job is not None:
                out = skill.block(joints, rates, gyro, accel, t_end, depth=depth)
            else:
                out = skill.block(joints, rates, gyro, accel, t_end, override=lambda h, tt: np.zeros(3))
            targetq, twist, heading, mode, fallen = out
            pipe.send((targetq, twist, heading, mode, bool(fallen), skill.p.copy(), skill.stance))
        pipe.send(dict(result=skill.result, events=skill.events, sonic_calls=skill.network.tracker.calls,
                       visible_blocks=skill.visible_blocks, moving_blocks=skill.moving_blocks))
    finally:
        pipe.close()


def _capture_depth(renderer, m, d, rng, seed):
    renderer.update_scene(d, camera='g1_head_rgb')
    renderer.enable_depth_rendering()
    try:
        depth = renderer.render().copy()
    finally:
        renderer.disable_depth_rendering()
    if seed:
        depth = depth + rng.normal(0, .0006, depth.shape)
        depth[rng.random(depth.shape) < .05] = 0.
    return depth.astype(np.float32)


def run(out, cond, seed, load=0., solver='release'):
    from .motion import observe_qpos
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    root = Path(os.environ['TRIM_ROOT'])
    weights = os.environ['TRIM_MODELS']
    rng = np.random.default_rng(seed)
    onset = float(rng.uniform(*ONSET))
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    if cond.startswith(('yawrate:', 'cmd:', 'burst:', 'xburst:', 'hwalk:')):
        # Empty floor: racks, sources and parts take no part in the yaw-curve characterisation (robot and floor only).
        for g in range(m.ngeom):
            if (m.geom(g).name or '').startswith(('target', 'source', 'part')):
                m.geom_contype[g] = 0
                m.geom_conaffinity[g] = 0
    if solver == 'stick':
        m.opt.impratio = 50.      # engine.py convention: development bracket, physics model only
    elif solver != 'release':
        raise ValueError('Unknown solver profile')
    d = mj.MjData(m)
    assert np.isclose(m.opt.timestep, .001) and m.nu == 43
    vis = cond in VIS
    if vis:
        d.qpos[:50] = observe_qpos(root, 'S13')
        dock_range = -float(d.qpos[0])   # requested dock stance; rack front at x=0 as in approach.py
    else:
        d.qpos[[m.joint(n).qposadr[0] for n in sonic.NAMES]] = sonic.HOME
        d.qpos[:3] = ROOT_START
        d.qpos[:2] = ROOT_START[:2] + rng.uniform(-.03, .03, 2)
        dock_range = None
        yaw0 = rng.uniform(-.03, .03)
        d.qpos[3:7] = [np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)]
    if vis:
        yaw0 = rng.uniform(-.03, .03)
        d.qpos[3:7] = [np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)]
        d.qpos[:2] += rng.uniform(-.03, .03, 2)
    mj.mj_forward(m, d)
    feet = [m.body(s + '_ankle_roll_link').id for s in ('left', 'right')]
    floor = m.geom('floor').id
    hand = m.body('right_wrist_yaw_link').id
    pelvis = m.body('pelvis').id
    qa = m.jnt_qposadr[m.actuator_trnid[:, 0]]
    va = m.jnt_dofadr[m.actuator_trnid[:, 0]]
    lim = m.jnt_actfrcrange[m.actuator_trnid[:, 0]]
    parent, child = mp.get_context('spawn').Pipe()
    p = mp.get_context('spawn').Process(target=_worker, args=(child, root, weights, cond, onset, dock_range))
    p.start()
    child.close()
    kp, kd = parent.recv()
    count = 20
    gyro_hist = np.zeros((count, 3)); accel_hist = np.zeros((count, 3))
    trace = []
    is_turn = (cond in RAW and RAW[cond] and RAW[cond][0] == 'turn') or (cond in SKILL and SKILL[cond][0] == 'turn') \
        or cond.startswith('skillturn:')
    duration = (20.0 if ((cond in SKILL or cond.startswith('skillturn:')) and is_turn) else TURN_DURATION) if is_turn \
        else (VIS_DURATION if vis else DURATION)
    yaw_start = _yaw(d.qpos[3:7])
    base0 = d.qpos[:2].copy()
    fwd0 = np.array([np.cos(yaw_start), np.sin(yaw_start)])
    renderer = None
    if vis:
        renderer = mj.Renderer(m, height=540, width=960, max_geom=max(5200, m.ngeom + 250))
        renderer.__enter__()
    try:
        for i in range(round(duration / CONTROL)):
            t_end = round((i + 1) * CONTROL, 6)
            depth = None
            if vis and i % DEPTH_EVERY == 0:
                mj.mj_forward(m, d)
                depth = _capture_depth(renderer, m, d, rng, seed)
            joints = d.qpos[7:50].copy()
            rates = d.qvel[6:49].copy()
            parent.send((joints, rates, gyro_hist.copy(), accel_hist.copy(), t_end, depth))
            targetq, twist, heading, mode, fallen, odo, stance = parent.recv()
            ground = _ground(m, d, feet, floor)
            fell = bool(d.qpos[2] < .55 or np.degrees(np.arccos(np.clip(sonic.rotation(d.qpos[3:7])[2, 2], -1, 1))) > 25)
            trace.append(dict(t=round(i * CONTROL, 3), base=d.qpos[:3].tolist(), quat=d.qpos[3:7].tolist(),
                              twist=twist.tolist(), heading=float(heading), mode=mode,
                              ground=ground.tolist(), fell=fell,
                              hand=d.xpos[hand].tolist(), pelvis_R=d.xmat[pelvis].tolist(),
                              feet=d.xpos[feet].tolist(), fallen_sensor=fallen,
                              odo=odo.tolist(), stance=int(stance)))
            d.xfrc_applied[:] = 0.
            if load and t_end >= onset:
                d.xfrc_applied[hand, :3] = [load, 0., 0.]
            for j in range(count):
                d.ctrl[:] = np.clip(kp * (targetq - d.qpos[qa]) - kd * d.qvel[va], lim[:, 0], lim[:, 1])
                mj.mj_step(m, d)
                gyro_hist[j] = d.sensor('imu-pelvis-angular-velocity').data
                accel_hist[j] = d.sensor('imu-pelvis-linear-acceleration').data
    finally:
        if renderer is not None:
            renderer.__exit__(None, None, None)
    parent.send(None)
    tail = parent.recv()
    parent.close()
    p.join(timeout=5)
    if p.exitcode not in (0, None):
        raise RuntimeError('controller failure')
    tr = trace
    base = np.array([x['base'] for x in tr])
    # Scoring uses plant truth (pelvis quaternion). The controller estimate is kept separately.
    head = np.unwrap(np.array([_yaw(x['quat']) for x in tr]))
    head_est = np.unwrap(np.array([x['heading'] for x in tr]))
    fwd = np.array([[np.cos(h), np.sin(h)] for h in head])
    vel = np.gradient(base[:, :2], CONTROL, axis=0)
    body_v = np.stack([np.sum(vel * fwd, 1), np.sum(vel * np.stack([-fwd[:, 1], fwd[:, 0]], 1), 1)], 1)
    wz = np.gradient(head, CONTROL)
    t = np.array([x['t'] for x in tr])
    if cond.startswith('yawrate:'):
        window = YAW_CURVE_S
    elif cond.startswith('cmd:'):
        window = CMD_CURVE_S
    elif cond.startswith(('burst:', 'xburst:')):
        window = float(cond.split(':')[2])
    elif cond.startswith('hwalk:'):
        window = 16.0
    elif cond.startswith('walk:'):
        window = DURATION
    elif cond in RAW and RAW[cond] and RAW[cond][0] != 'turn':
        window = RAW[cond][2]
    elif cond in DBX:
        window = DBX[cond][0][2]
    else:
        window = 4.0
    act = (t >= onset) & (t < onset + window)
    fell = any(x['fell'] for x in tr)
    fellen_sensor = any(x['fallen_sensor'] for x in tr)
    slip = []
    for k in range(1, len(tr)):
        for si in range(2):
            if tr[k]['ground'][si] and tr[k - 1]['ground'][si] and act[k]:
                f0 = np.array(tr[k - 1]['feet'][si]); f1 = np.array(tr[k]['feet'][si])
                slip.append(float(np.linalg.norm((f1 - f0)[:2]) / CONTROL))
    rel_pelvis = np.array([np.array(x['pelvis_R']).reshape(3, 3).T @ (np.array(x['hand']) - np.array(x['base']))
                           for x in tr])
    drift = float(np.linalg.norm(rel_pelvis - rel_pelvis[0], axis=1)[act].max()) if act.any() else float('nan')
    disp = base[-1, :2] - base0
    # Odometry belief frame: the controller starts with identity attitude, so its world is the
    # plant world rotated by -yaw_start. Compare in that frame.
    R_belief = np.array([[np.cos(-yaw_start), -np.sin(-yaw_start)], [np.sin(-yaw_start), np.cos(-yaw_start)]])
    odo = np.array([x['odo'] for x in tr])
    odo_truth = (base[:, :2] - base0) @ R_belief.T
    report = dict(cond=cond, seed=seed, load_N=load, onset_s=onset, dev_only_load=bool(load),
                  fell=bool(fell), fallen_sensor_flag=bool(fellen_sensor),
                  achieved_body_vx_mean=float(body_v[act, 0].mean()) if act.any() else None,
                  achieved_body_vy_mean=float(body_v[act, 1].mean()) if act.any() else None,
                  achieved_wz_mean=float(wz[act].mean()) if act.any() else None,
                  final_yaw_change_rad=float(head[-1] - head[0]),
                  final_yaw_estimate_rad=float(head_est[-1] - head_est[0]),
                  final_yaw_error_rad=float((head_est[-1] - head_est[0]) - (head[-1] - head[0])),
                  truth_forward_m=float(disp @ fwd0), truth_lateral_m=float(disp @ np.array([-fwd0[1], fwd0[0]])),
                  displacement_m=float(np.linalg.norm(disp)),
                  stance_slip_mps_median=float(np.median(slip)) if slip else None,
                  stance_slip_mps_p95=float(np.percentile(slip, 95)) if slip else None,
                  hand_pelvis_drift_mm=drift * 1000 if drift == drift else None,
                  min_pelvis_z=float(base[:, 2].min()),
                  odometry_error_end_m=(odo[-1, :2] - odo_truth[-1]).tolist(),
                  odometry_error_max_m=float(np.linalg.norm(odo[:, :2] - odo_truth, axis=1).max()),
                  controller=tail)
    tilt = np.degrees(np.arccos(np.clip([sonic.rotation(np.array(x['quat']))[2, 2] for x in tr], -1, 1)))
    report['peak_tilt_deg'] = float(tilt.max())
    if vis and tail.get('result'):
        # Truth at the moment of the primitive verdict, not at run end.
        k = min(len(tr) - 1, int(round((tail['events'][0][0] + tail['result']['duration_s']) / CONTROL)))
        back_at_finish = float(-((base[k, :2] - base0) @ fwd0))
        report['truth_step_back_m'] = back_at_finish
        report['truth_step_error_m'] = back_at_finish - float(VIS[cond][1])
        report['truth_step_back_at_run_end_m'] = float(-(disp @ fwd0))
        report['primitive_ok'] = bool(tail['result']['ok'])
    if cond in SKILL and SKILL[cond][0] == 'turn' and tail.get('result'):
        # Score at the moment the primitive reported its verdict, not at run end (post-stop drift).
        k = min(len(tr) - 1, int(round((tail['events'][0][0] + tail['result']['duration_s']) / CONTROL)))
        yaw_at_end = float(head[k] - head[0])
        report['truth_yaw_at_finish_rad'] = yaw_at_end
        report['truth_turn_error_rad'] = yaw_at_end - SKILL[cond][1]
        report['post_finish_drift_rad'] = float(head[-1] - head[k])
    np.savez_compressed(out / 'trace.npz', base=base, body_v=body_v, heading=head, heading_estimate=head_est,
                        twist=np.array([x['twist'] for x in tr]), mode=np.array([x['mode'] for x in tr]),
                        fell=np.array([x['fell'] for x in tr]), odo=odo, odo_truth=odo_truth,
                        stance=np.array([x['stance'] for x in tr]),
                        ground=np.array([x['ground'] for x in tr]), feet=np.array([x['feet'] for x in tr]))
    (out / 'result.json').write_text(json.dumps(report, indent=2, allow_nan=False, default=str) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'controller'}, default=str), flush=True)
    return report


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--cond', required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--load', type=float, default=0.)
    ap.add_argument('--solver', choices=['release', 'stick'], default='release')
    a = ap.parse_args()
    run(a.out, a.cond, a.seed, a.load, solver=a.solver)
