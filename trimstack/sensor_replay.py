"""Rebuild 1 ms commands from saved policy inputs and compare after inference.

Run as python -m trimstack.sensor_replay RUN_ID ... at the recorded revision.
No simulation steps or scene-state logs are used. The only plant information
read here is the order, the library and the recorded onboard sensor stream.
The reference commands are opened only after all predictions are final.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path

import numpy as np

from .job import ROOT, STORE
from .policy import Controller, Mission, Sample
from .vision import estimate


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def bus_check(rows, dt):
    require(np.shape(dt)==() and float(dt)==.001, 'Expected a 1 ms sample clock')
    require(rows.ndim==2 and rows.shape[1]==92 and len(rows)>0 and
            rows.dtype==np.float64 and np.isfinite(rows).all(), 'Invalid joint or IMU bus')
    return rows


def image(path, keys):
    with np.load(path,allow_pickle=False) as packet:
        require(sorted(packet.files)==sorted(keys), 'Invalid camera schema')
        rgb=packet['rgb'] if 'rgb' in keys else None
        depth=packet['depth'] if 'depth' in keys else None
    if rgb is not None:
        require(rgb.shape==(540,960,3) and rgb.dtype==np.uint8,'Invalid RGB frame')
    if depth is not None:
        require(depth.shape==(540,960) and depth.dtype==np.float32,'Invalid depth frame')
    return rgb,depth


def replay(folder):
    meta=json.loads((folder/'order.json').read_text())
    config=meta['config']
    source=config['source']
    walk=not meta['robot_docked']
    files=['policy.py','motion.py','vision.py','grasps.py','job.py']
    if walk:
        files+=['approach.py','approach_align.py','unloaded.py','unloaded_dock.py']
    for name in files:
        digest=hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
        require(digest==source[name], 'Policy version mismatch in '+name)
    # Do not pass configuration, seeds, run filenames or historical outputs to Mission.
    order=meta['order']
    lib=json.loads((folder/'library.json').read_text())
    require(lib['part_id']==order['part'], 'Library mismatch')
    weights=Path(os.environ['TRIM_MODELS']) if walk else None
    with np.load(folder/'bus.npz',allow_pickle=False) as packet:
        require(sorted(packet.files)==['ctrl','dt','sensors'],'Invalid bus schema')
        rows=bus_check(packet['sensors'],packet['dt'])
    policy=Mission(ROOT,order,lib,weights)
    observed_at=None if walk else 650
    predicted=[]
    phases=[]
    dock_frames=0
    reason=''
    for k,row in enumerate(rows):
        rgb=depth=None
        if policy.approach is not None and k%100==0:
            rgb,depth=image(folder/'docking'/f'{k:05d}.npz',['depth'])
            dock_frames+=1
        elif k==observed_at:
            rgb,depth=image(folder/'sensors.npz',['rgb','depth'] if config['depth'] else ['rgb'])
        obs=Sample(round(k*.001,6),row[:43].copy(),row[43:86].copy(),
                   row[86:89].copy(),row[89:92].copy(),rgb,depth)
        cmd,phase,_,reason,data=policy.tick(obs)
        if data and data.get('dock',{}).get('ready'):
            observed_at=k+1
        require(np.shape(cmd)==(43,) and np.isfinite(cmd).all(),'Invalid replay torque')
        if not phases or phases[-1]!=phase:
            phases.append(phase)
        predicted.append(cmd.copy())
        if reason:
            require(k+1==len(rows),'Replay ended before saved bus')
    # Validation only. No logged output is ever fed back to the policy.
    predicted=np.asarray(predicted)
    with np.load(folder/'bus.npz',allow_pickle=False) as packet:
        logged=packet['ctrl']
    require(logged.shape==predicted.shape and logged.dtype==predicted.dtype,'Incomplete comparison')
    same=logged.view('u8')==predicted.view('u8')
    return dict(run=folder.name,revision=config['revision'][:8],walk=walk,
                ticks=len(rows),scalars=int(logged.size),docking_frames=dock_frames,
                observed_ms=observed_at if observed_at is not None and observed_at<len(rows) else None,
                final_command_status=reason or phases[-1],
                exact=bool(same.all()),different_commands=int((~same.all(axis=1)).sum()),
                max_abs_delta=float(np.max(np.abs(predicted-logged))))


def negatives():
    result={}
    for key,op in [
        ('extra_sensor_column',lambda:bus_check(np.zeros((2,93)),.001)),
        ('nonfinite_encoder',lambda:bus_check(np.full((2,92),np.nan),.001)),
        ('wrong_clock',lambda:bus_check(np.zeros((2,92)),.002)),
        ('invalid_policy_schema',lambda:Controller.tick(None,{'t':0.})),
    ]:
        try:
            op()
        except ValueError:
            result[key]=True
        else:
            result[key]=False
    rgb=np.zeros((540,960,3),np.uint8)
    depth=np.ones(rgb.shape[:2],np.float32)
    for key,dt in [('stale',.151),('future',-.001)]:
        answer=estimate(rgb,depth,dict(frame_s=0.,now_s=dt))
        result[key]=not answer['ok'] and answer['reason']=='stale frame'
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs',nargs='+')
    p.add_argument('--out',type=Path)
    a=p.parse_args()
    checks=negatives()
    evidence=dict(scope='Offline sensor replay only. No terminal no-command check or task score.',
                  boundary_checks=checks,trials=[])
    for name in a.runs:
        require(name not in ('.','..') and Path(name).name==name, 'Expected a run ID')
        record=replay(STORE/name)
        evidence['trials'].append(record)
        print(json.dumps(record),flush=True)
    encoded=json.dumps(evidence,indent=2,allow_nan=False)+'\n'
    if a.out:
        with a.out.open('x') as f:
            f.write(encoded)
    else:
        print(encoded)
    if not all(checks.values()) or not all(t['exact'] for t in evidence['trials']):
        raise SystemExit(1)

