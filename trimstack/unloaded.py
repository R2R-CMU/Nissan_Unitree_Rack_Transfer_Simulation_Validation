"""Offline, unloaded G1 locomotion gate. Does not command any hardware.

Run with python -m trimstack.unloaded --root RELEASE --weights WEIGHTS --out NEW_PATH
The subprocess receives joint encoders and pelvis gyroscope only. SONIC's data
fields are rebuilt from those samples on the empty-cell model. True position and
orientation, contacts and warnings are used exclusively by the scoring process.
"""
import argparse
import json
import multiprocessing as mp
from pathlib import Path
from types import SimpleNamespace
from time import perf_counter

import mujoco as mj
import numpy as np

from sim_kitting.fullstack import sonic
from sim_kitting.fullstack.sonic_rack import PLANNER_SHA, SonicRackLocomotion

CASES = {
    'approach': (0.32, 0., 0.),
    'left': (0.25, 0., 0.45),
    'right': (0.25, 0., -0.45),
    'lateral': (0., -0.25, 0.),
}
DURATION = 4.5
FREQUENCY = 50


def _model(root):
    m = mj.MjModel.from_xml_path(str(root / 'approach.xml'))
    assert m.nq == 50 and m.nu == 43
    return m


def _joint_set(m):
    j = m.actuator_trnid[:, 0]
    return m.jnt_qposadr[j], m.jnt_dofadr[j], m.jnt_actfrcrange[j]


def _control(pipe, root, weights, command):
    m = _model(root)
    data = SimpleNamespace(qpos=np.zeros(50), qvel=np.zeros(49))
    # Level start, a heading relative to the starting direction; no global yaw sensor.
    data.qpos[3] = 1.
    limbs = np.array([m.actuator(n).id for n in sonic.NAMES])
    job = SimpleNamespace(model=m, data=data, targetq=np.zeros(43),
                          kp=np.zeros(43), kd=np.zeros(43), leg_a=limbs[:12])
    job.targetq[limbs] = sonic.HOME
    network = SonicRackLocomotion(job, weights)
    for i in range(43):
        n = m.actuator(i).name
        if i in job.leg_a:
            continue
        if '_hand_' in n:
            job.kp[i], job.kd[i] = 4.2, .052
        elif 'wrist' in n:
            job.kp[i], job.kd[i] = 140, 3.5
        elif 'waist' in n:
            job.kp[i], job.kd[i] = 420, 13
        else:
            job.kp[i], job.kd[i] = 330, 9
    pipe.send((job.kp, job.kd))
    history = []
    while True:
        packet = pipe.recv()
        if packet is None:
            break
        q, v, gyro = packet
        assert q.shape == (43,) and v.shape == q.shape and gyro.shape[1:] == (3,)
        data.qpos[7:] = q
        data.qvel[6:] = v
        for rate in gyro:
            mj.mju_quatIntegrate(data.qpos[3:7], rate, m.opt.timestep)
        data.qvel[3:6] = gyro[-1] if len(gyro) else 0.
        seconds = len(history) / FREQUENCY
        twist = np.zeros(3)
        R = sonic.rotation(data.qpos[3:7])
        heading = np.arctan2(R[1,0], R[0,0])
        if .5 <= seconds < 3.0:
            twist[:2] = command[:2]
            desired = command[2] * np.clip((seconds - .5) / 1.1, 0., 1.)
            twist[2] = np.clip((desired - heading) * 1.1, -.42, .42)
        start = perf_counter()
        network.command(twist)
        history.append((perf_counter() - start) * 1000)
        pipe.send((job.targetq, twist, heading))
    pipe.send(dict(sonic_calls=network.tracker.calls, plans=network.plans,
                   sonic_ms_median_p95_max=np.percentile(history,[50,95,100]).tolist()))
    pipe.close()


def _score(m, d):
    floor = m.geom('floor').id
    feet = [m.body(s + '_ankle_roll_link').id for s in ('left', 'right')]
    pelvis = m.body('pelvis').id
    ground = np.zeros(2, bool)
    invalid = False
    for a,b in d.contact.geom:
        ba,bb = m.geom_bodyid[[a,b]]
        if m.body_rootid[ba] != pelvis and m.body_rootid[bb] != pelvis:
            continue
        if a == floor or b == floor:
            bid = bb if a == floor else ba
            if bid in feet:
                ground[feet.index(bid)] = True
            else:
                invalid = True
        elif m.body_rootid[ba] != m.body_rootid[bb]:
            invalid = True
    return ground, invalid


def run(root, weights, out, case, initial_yaw=0.):
    out.mkdir(parents=True, exist_ok=False)
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    d = mj.MjData(m)
    qa, va, limits = _joint_set(m)
    assert np.isclose(m.opt.timestep, .001) and m.nu == 43
    d.qpos[[m.joint(n).qposadr[0] for n in sonic.NAMES]] = sonic.HOME
    d.qpos[:3] = [-1.65, .62, .765]
    d.qpos[3:7] = [np.cos(initial_yaw / 2), 0, 0, np.sin(initial_yaw / 2)]
    mj.mj_forward(m,d)
    count = int(round(1 / FREQUENCY / m.opt.timestep))
    gyro = np.empty((count,3))
    start = d.qpos[:3].copy()
    parent, child = mp.get_context('spawn').Pipe()
    p = mp.get_context('spawn').Process(target=_control, args=(child,root,weights,CASES[case]))
    p.start()
    child.close()
    kp,kd = parent.recv()
    frames, sensor, control, contact = [], [], [], []
    air = np.zeros(2)
    landing = np.zeros(2,int)
    n_invalid = 0
    tic = perf_counter()
    for i in range(round(DURATION * FREQUENCY)):
        # Sensor packet at the beginning of this 20 ms control period.
        packet = (d.qpos[7:50].copy(), d.qvel[6:49].copy(), gyro.copy() if i else gyro[:0])
        parent.send(packet)
        target, twist, yaw_est = parent.recv()
        sensor.append(np.r_[packet[0], packet[1], packet[2].ravel() if i else np.zeros(count*3)])
        ground, invalid = _score(m,d)
        contact.append([*ground,invalid])
        n_invalid += int(invalid)
        frames.append(d.qpos.copy())
        landing += ground & (air > .04)
        air = np.where(ground, 0, air + 1/FREQUENCY)
        control.append(np.r_[twist, yaw_est, target])
        for j in range(count):
            torque = kp * (target - d.qpos[qa]) - kd * d.qvel[va]
            d.ctrl[:] = np.clip(torque,limits[:,0],limits[:,1])
            mj.mj_step(m,d)
            gyro[j] = d.sensor('imu-pelvis-angular-velocity').data
    wall = perf_counter() - tic
    parent.send(None)
    timing = parent.recv()
    p.join(timeout=4)
    if p.exitcode != 0:
        raise RuntimeError('SONIC controller failure')
    parent.close()
    frames.append(d.qpos.copy())
    frames = np.asarray(frames)
    np.savez_compressed(out/'trace.npz', qpos=frames, sensors=sensor, targets=control,
                        floor_and_invalid=contact, initial_ctrl_gains=np.stack([kp,kd]))
    base = frames[:,:3]
    orientations = np.array([sonic.rotation(q[3:7]) for q in frames])
    heading = np.unwrap(np.arctan2(orientations[:,1,0],orientations[:,0,0]))
    turn = heading[-1] - heading[0]
    delta = base[-1] - start
    signed = np.dot(delta[:2], sonic.rotation(frames[0,3:7])[:2,0 if case!='lateral' else 1])
    progress = float(signed if case != 'lateral' else -signed)
    tilt = np.degrees(np.arccos(np.clip(orientations[:,2,2],-1,1)))
    warnings = int(d.warning.number.sum())
    settled = float(np.linalg.norm(base[-1,:2]-base[-26,:2]))
    # Engineering gait gate only. This is neither centimeter docking nor Nissan task success.
    ok = bool(progress > .3 and abs(turn - CASES[case][2]) < .25 and
              tilt.max() < 25 and base[:,2].min() > .60 and min(landing) >= 1 and
              n_invalid == 0 and warnings == 0 and settled < .075)
    report = dict(case=case, passed=ok, initial_yaw_rad=initial_yaw, command=CASES[case],
                  sim_s=float(d.time), wall_s=wall, rtf=d.time/wall,
                  displacement_m=delta.tolist(), progress_m=progress, turn_rad=float(turn),
                  min_pelvis_z_m=float(base[:,2].min()), peak_tilt_deg=float(tilt.max()),
                  final_half_second_drift_m=settled, landings=landing.tolist(),
                  invalid_contact_frames_50hz=n_invalid, warnings=warnings, **timing,
                  trace_sha256=sonic.file_sha256(out/'trace.npz'))
    (out/'result.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report),flush=True)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--weights',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--cases',nargs='+',choices=CASES,default=list(CASES))
    parser.add_argument('--yaw',type=float,default=0.)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    trials=[run(args.root,args.weights,args.out/c,c,args.yaw) for c in args.cases]
    summary=dict(model_hash=sonic.file_sha256(args.root/'g1_free.xml'),
                 code_sha256=sonic.file_sha256(__file__),mujoco=mj.__version__,
                 weights={**{f:sonic.ASSETS[f] for f in ('model_encoder.onnx','model_decoder.onnx')},
                          'planner_sonic.onnx':PLANNER_SHA},trials=trials)
    (args.out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')

