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

from .job import ROOT, STORE, sha
from .policy import Controller, Mission, Sample
from .vision import estimate


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def bus_check(rows, dt):
    require(np.shape(dt)==() and float(dt)==.001, 'Expected a 1 ms sample clock')
    require(rows.ndim==2 and rows.shape[1]==94 and len(rows)>0 and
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


def frame_clock(ticks, times, count):
    require(ticks.ndim==1 and times.shape==ticks.shape and
            (not ticks.size or ticks.dtype.kind in 'iu') and times.dtype.kind=='f',
            'Invalid camera clock schema')
    require(np.all((ticks>=0)&(ticks<count)) and np.all(ticks[1:]>ticks[:-1]),
            'Unordered, repeated or out-of-range camera tick')
    age=ticks*.001-times
    require(np.isfinite(times).all() and np.all(times>=0.) and
            np.all((age>=-1e-9)&(age<=.150000001)) and np.all(times[1:]>times[:-1]),
            'Invalid, stale or repeated image capture time')
    return dict(zip(ticks.tolist(),times.tolist()))


def sample(t,row,rgb,depth,frame_s):
    return Sample(t,row[:43].copy(),row[43:86].copy(),row[86:89].copy(),
                  row[89:92].copy(),rgb,depth,frame_s,row[92:94].copy())


def terminal_check(policy,folder,k):
    with np.load(folder/'terminal.npz',allow_pickle=False) as packet:
        require(sorted(packet.files)==['frame_s','sensors','t'],'Invalid exit schema')
        row,t,frame=packet['sensors'],packet['t'],packet['frame_s']
        require(row.shape==(94,) and t.shape==frame.shape==() and
                t.dtype.kind==frame.dtype.kind=='f' and abs(float(t)-k*.001)<1e-9,
                'Invalid exit sample or clock')
        bus_check(row[None,:],.001)
        frame_s=frame_clock(np.array([k]),frame[None],k+1)[k]
    rgb,depth=image(folder/'end_sensor.npz',['rgb','depth'])
    cmd,phase,_,reason,data=policy.tick(sample(float(t),row,rgb,depth,frame_s))
    require(cmd is None and phase=='Check extraction' and
            isinstance(data,dict) and isinstance(data.get('exit_check'),dict) and
            data.get('reason')==reason, 'Exit must return a decision without a motor command')
    # Read the reference only after the final policy decision.
    saved=json.loads((folder/'exit.json').read_text())
    return reason, (saved['exit_check']==data['exit_check'] and saved['reason']==reason)


def replay(folder):
    from tempfile import TemporaryDirectory
    from .sensor_contract import design_tree
    meta=json.loads((folder/'order.json').read_text())
    # The wrist configuration replays against the run's own scene variant (approach.xml with wrist_cam).
    source_root=folder/'wrist_root' if meta['config'].get('inhand_wrist') else ROOT
    with TemporaryDirectory(prefix='trim-replay-') as work:
        return replay_design(folder,design_tree(source_root,work))


def replay_design(folder,design):
    from .sensor_contract import public_job
    meta=json.loads((folder/'order.json').read_text())
    config=meta['config']
    source=config['source']
    from . import policy as _policy
    # A recorded run without the 'relook' key was made with re-look off, whatever the replayer's env says.
    # index_clear: runs recorded before the key was always written (pre-08ffb16b) relied on TRIM_INDEX_CLEAR_DEV,
    # so the env fallback is kept for that key only; any mismatch shows up as a command divergence, not a silent pass.
    settings=_policy.settings_for(dict(config,relook=bool(config.get('relook',False))))
    walk=not meta['robot_docked']
    files=['policy.py','motion.py','vision.py','grasps.py','job.py','sensor_contract.py','inhand.py','left_rest.py','gyro_bias.py']
    # gyro_bias.py is checked for every replay: recordings made before it existed have no digest and are refused by name.
    wrist=bool(config.get('inhand_wrist'))
    if wrist:
        files+=['inhand_filter.py','inhand_calibration.py']
    if walk:
        files+=['approach.py','approach_align.py','unloaded.py','unloaded_dock.py']
    for name in files:
        digest=hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
        require(digest==source.get(name), 'Policy version mismatch in '+name)
    # Do not pass seeds, run filenames or historical outputs to Mission. Only the fixed turn profile is passed.
    order=meta['order']
    lib=json.loads((folder/'library.json').read_text())
    require(lib['part_id']==order['part'], 'Library mismatch')
    weights=Path(os.environ['TRIM_MODELS']) if walk else None
    with np.load(folder/'bus.npz',allow_pickle=False) as packet:
        require(sorted(packet.files)==['ctrl','dt','sensors'],'Invalid bus schema')
        rows=bus_check(packet['sensors'],packet['dt'])
    with np.load(folder/'frames.npz',allow_pickle=False) as packet:
        require(sorted(packet.files)==['frame_s','ticks'],'Invalid frame clock schema')
        captures=frame_clock(packet['ticks'],packet['frame_s'],len(rows))
    job,library=public_job(order,lib)
    cam=config.get('in_hand_cam','g1_head_rgb')
    if 'in_hand_approach_sha' in meta:
        require(sha(design/'approach.xml')==meta['in_hand_approach_sha'],'Scene variant approach.xml differs from the recorded run')
    calibration=None
    if wrist:
        from .inhand_calibration import load_calibration
        cal=load_calibration(folder/'inhand_calibration.json')
        require(sha(folder/'inhand_calibration.json')==meta['inhand_wrist']['calibration_sha'],'Calibration differs from the recorded run')
        calibration=dict(X=cal['X'],cov=cal['cov'])
    policy=Mission(design,job,library,weights,settings,turn=config.get('turn'),cam=cam,calibration=calibration,issue=wrist,
                   selection=config.get('inhand_select'))
    # Amendment 4: depth-only hold frames and their recorded in-hand outputs.
    hold_frames=set(int(f.stem) for f in (folder/'hold').glob('*.npz')) if (folder/'hold').exists() else set()
    recorded={}
    if (folder/'in_hand.json').exists():
        recorded={r['k']:r for r in json.loads((folder/'in_hand.json').read_text())}
    require(set(recorded)==hold_frames,'Hold frames and recorded in-hand outputs disagree')
    hold_checked=0;hold_same=True
    # Left shoulder roll hold (recorded in the run config; absent or null = off). Applied to the policy's raw torque
    # exactly as the engine applies it, from the same sensed channels.
    roll=None
    if config.get('left_rest') is not None:
        from . import left_rest as _lr
        from .engine import model as _model
        xml=(folder/'scene.xml').read_text()
        roll=_lr.SensedRoll(_model(xml),_model(xml),_lr.checked_roll(config['left_rest']))
    observed_at=None if walk else 650
    predicted=[]
    phases=[]
    dock_frames=0
    pending_recapture=None
    reason=''
    for k,row in enumerate(rows):
        rgb=depth=None
        if policy.approach is not None and k%100==0:
            rgb,depth=image(folder/'docking'/f'{k:05d}.npz',['depth'])
            dock_frames+=1
        elif k==observed_at:
            rgb,depth=image(folder/'sensors.npz',['rgb','depth'] if config['depth'] else ['rgb'])
        elif k==pending_recapture:
            rgb,depth=image(folder/f'recapture-{k:05d}.npz',['rgb','depth'] if config['depth'] else ['rgb'])
            pending_recapture=None
        elif k in hold_frames:
            rgb,depth=image(folder/'hold'/f'{k:05d}.npz',['depth'])
        require((k in captures)==(rgb is not None or depth is not None),
                'Image and capture clock disagree at tick '+str(k))
        obs=sample(round(k*.001,6),row,rgb,depth,captures.get(k))
        cmd,phase,_,reason,data=policy.tick(obs)
        if roll is not None:cmd=roll.cmd(cmd,obs.joints,obs.rates,obs.accel)
        if data and data.get('recapture_request'):
            pending_recapture=k+1
        if data and data.get('dock',{}).get('ready'):
            observed_at=k+1
        if data and 'in_hand' in data and rgb is None and depth is not None:
            require(k in hold_frames,'In-hand output without a hold frame at tick '+str(k))
            hold_checked+=1
            same_k=json.loads(json.dumps(data['in_hand'],allow_nan=False))==recorded[k]['in_hand']
            if wrist:
                same_k=same_k and json.loads(json.dumps(data['in_hand_issued'],allow_nan=False))==recorded[k]['in_hand_issued']
            hold_same=hold_same and same_k
        require(np.shape(cmd)==(43,) and np.isfinite(cmd).all(),'Invalid replay torque')
        if not phases or phases[-1]!=phase:
            phases.append(phase)
        predicted.append(cmd.copy())
        if reason:
            require(k+1==len(rows),'Replay ended before saved bus')
    exit_reason=exit_exact=None
    if reason=='visual lift confirmation required' and config['depth']:
        exit_reason,exit_exact=terminal_check(policy,folder,len(rows))
    else:
        require(not (folder/'terminal.npz').exists() and not (folder/'exit.json').exists(),
                'Unexpected terminal decision')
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
                terminal_status=exit_reason,terminal_exact=exit_exact,
                hold_frames=len(hold_frames),hold_checked=hold_checked,hold_exact=bool(hold_same and hold_checked==len(recorded)),
                exact=bool(same.all() and exit_exact is not False and hold_same and hold_checked==len(recorded)),
                different_commands=int((~same.all(axis=1)).sum()),
                max_abs_delta=float(np.max(np.abs(predicted-logged))))


def negatives():
    result={}
    for key,op in [
        ('extra_sensor_column',lambda:bus_check(np.zeros((2,93)),.001)),
        ('nonfinite_encoder',lambda:bus_check(np.full((2,94),np.nan),.001)),
        ('wrong_clock',lambda:bus_check(np.zeros((2,94)),.002)),
        ('repeated_capture',lambda:frame_clock(np.array([100,200]),np.array([.1,.1]),201)),
        ('stale_capture',lambda:frame_clock(np.array([200]),np.array([.049]),201)),
        ('future_capture',lambda:frame_clock(np.array([200]),np.array([.201]),201)),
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
    evidence=dict(scope='Sensor replay including the exit decision when requested. No task score.',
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

