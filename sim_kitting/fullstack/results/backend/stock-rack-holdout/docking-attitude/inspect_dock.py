"""Replay stock control, compare tilt to head images and independently score foot contact."""
import argparse
import collections
import json
from pathlib import Path

import cv2
import mujoco
import numpy as np

from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack import onboard_replay
from sim_kitting.fullstack.onboard_top_empty import optical_fit
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners


def angle(a, b):
    return float(np.degrees(np.arccos(np.clip(a @ b, -1, 1))))


def observations(folder):
    rows = []
    detector = PrintedPartReader().detector
    survey = surveyed_tag_corners()
    original = InspectionPolicy.update
    load_frame = onboard_replay.camera_frame
    last_head = None

    def read_exposure(directory, entry):
        nonlocal last_head
        frame = load_frame(directory, entry)
        if entry['camera'] == 'head':
            last_head = frame
        return frame

    def observe(policy, sample, frames):
        output = original(policy, sample, frames)
        if sample.time < 0.5:  # blind-start replay ends at 3 s and has no tag fixes
            return output
        if not policy.nav.valid:
            return output
        body = policy.data.body('pelvis').xmat.reshape(3,3)
        row = dict(t=float(sample.time), phase=policy.phase, gravity=body[2].tolist(),
                   requested=policy.cmd.tolist())
        rows.append(row)
        # The stock serial-reader wrapper strips depth from a copy of the frame
        # for its inner policy. Compare the independent optical estimate using
        # the actual sensor packet saved at this exact time.
        frame = last_head if last_head is not None and abs(last_head.timestamp - sample.time) <= 1e-5 else None
        if frame is None or frame.depth is None:
            return output
        corners, ids, _ = detector.detectMarkers(frame.rgb)
        detected = {} if ids is None else {int(k): p.reshape(4,2) for k,p in zip(ids.flat,corners)}
        if len(survey.keys() & detected.keys()) < 2:
            return output
        fit = optical_fit(detected, survey, frame.depth, frame.intrinsics(), (.12,3.0))
        if fit is not None:
            head = policy.data.cam('g1_head_rgb').xmat.reshape(3,3)
            relative = body.T @ head @ np.diag([1.,-1.,-1.])
            row['optical_gravity'] = (fit[0].T @ relative.T)[2].tolist()
        return output

    InspectionPolicy.update = observe
    onboard_replay.camera_frame = read_exposure
    try:
        receipt = onboard_replay.replay(folder)
    finally:
        InspectionPolicy.update = original
        onboard_replay.camera_frame = load_frame
    return rows, receipt


def score(folder, observations):
    # Only this independent evaluator reads the world, after all sensor estimates are fixed.
    with np.load(folder/'trajectory.npz', allow_pickle=False) as archive:
        trace = {key:archive[key] for key in ('time','qpos','qvel','phase')}
    model = mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    data = mujoco.MjData(model)
    floor = model.geom('floor').id
    foot_names = {model.body(side+'_ankle_roll_link').id:side for side in ('left','right')}
    floor_geoms = {i for i in range(model.ngeom) if model.body(int(model.geom_bodyid[i])).name=='world' and model.geom_contype[i] and i==floor}
    scored=[]
    for row in observations:
        i = int(np.searchsorted(trace['time'],row['t']))
        assert i < len(trace['time']) and abs(trace['time'][i]-row['t']) < 1e-5
        data.qpos[:] = trace['qpos'][i]
        data.qvel[:] = trace['qvel'][i]
        mujoco.mj_kinematics(model,data)
        mujoco.mj_comPos(model,data)
        mujoco.mj_collision(model,data)
        pelvis = data.body('pelvis')
        g = pelvis.xmat.reshape(3,3)[2]
        result=dict(t=row['t'], phase=row['phase'], pelvis_xy=local('target',pelvis.xpos)[:2].tolist(),
                    tilt_error=angle(np.asarray(row['gravity']),g), rack_contacts=set(), foot={})
        if 'optical_gravity' in row:
            result['optical_error']=angle(np.asarray(row['optical_gravity']),g)
        points=collections.defaultdict(list)
        for c in data.contact:
            if c.dist > .0005:
                continue
            a,b=map(int,c.geom)
            for a,b in ((a,b),(b,a)):
                body=int(model.geom_bodyid[a]); other=model.body(int(model.geom_bodyid[b])).name
                if body in foot_names and b in floor_geoms:
                    points[body].append(c.pos.copy())
                if other=='target_cart' and body and (body in foot_names or model.body(body).name.endswith('_link') or model.body(body).name=='pelvis'):
                    result['rack_contacts'].add(model.body(body).name+' / '+model.geom(b).name)
        for body,contacts in points.items():
            jac=np.empty((3,model.nv)); mujoco.mj_jac(model,data,jac,None,np.mean(contacts,axis=0),body)
            v=jac@data.qvel
            result['foot'][foot_names[body]]=dict(tangent_speed=float(np.linalg.norm(v[:2])), ankle=local('target',data.xpos[body]).tolist())
        result['rack_contacts']=sorted(result['rack_contacts']); scored.append(result)
    return scored


def summary(rows, a, b):
    selected=[r for r in rows if a<=r['t']<b]
    if not selected:
        return None
    vision=[r for r in selected if 'optical_error' in r]
    ground=[v['tangent_speed'] for r in selected for v in r['foot'].values()]
    rack=collections.Counter(i for r in selected for i in r['rack_contacts'])
    touchdowns=[]
    for side in ('left','right'):
        pos=[]
        for previous,current in zip(selected,selected[1:]):
            if side not in previous['foot'] and side in current['foot']:
                pos.append(current['foot'][side]['ankle'][0])
        touchdowns.extend(np.diff(pos).tolist())
    return dict(from_s=a,to_s=b,ticks=len(selected),optical_comparisons=len(vision),
                estimate_tilt_median_deg=round(float(np.median([r['tilt_error'] for r in selected])),2),
                estimate_tilt_on_optical_frames_median_deg=round(float(np.median([r['tilt_error'] for r in vision])),2) if vision else None,
                camera_tilt_median_deg=round(float(np.median([r['optical_error'] for r in vision])),2) if vision else None,
                min_foot_contact_ticks=sum(bool(r['foot']) for r in selected),
                ground_contact_samples=len(ground),contact_speed_median_mps=round(float(np.median(ground)),3) if ground else None,
                pelvis_motion_m=round(selected[-1]['pelvis_xy'][0]-selected[0]['pelvis_xy'][0],4),
                same_foot_touchdown_step_m=[round(x,3) for x in touchdowns],
                rack_contact_ticks=sum(bool(r['rack_contacts']) for r in selected),contacts=dict(rack))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('output',type=Path);args=p.parse_args()
    cv2.setNumThreads(1)
    obs,receipt=observations(args.run)
    rows=score(args.run,obs)
    times=collections.defaultdict(list)
    for r in rows:times[r['phase']].append(r['t'])
    spans={k:(v[0],v[-1]+1e-6) for k,v in times.items() if k in ('insert','preinsert','carry','close','inspect_load')}
    if args.run.name=='stock-pilot-am-2946971498-head-rgbd-s02':
        spans.update(early_retreat=(41.,42.68),late_retreat=(55.,60.7))
    results={k:summary(rows,*v) for k,v in spans.items()}
    args.output.write_text(json.dumps(dict(run=args.run.name,replay=receipt,windows=results),indent=2)+'\n');print(args.run.name,results,flush=True)
