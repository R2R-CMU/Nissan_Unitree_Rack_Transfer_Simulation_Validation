"""Replay sensor-only control, then score recorded attitude against independent world data."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import mujoco
import numpy as np
from sim_kitting.fullstack import onboard_replay, onboard_hatch_withdrawal
from sim_kitting.fullstack.onboard_state import rotation

study=Path(__file__).resolve().parent
parser=argparse.ArgumentParser()
parser.add_argument('run',type=Path)
parser.add_argument('condition',choices=('stock','candidate','stock-prefix'))
args=parser.parse_args()
folder=args.run.resolve(); cv2.setNumThreads(1)
snapshots=[]
changes=[]
class PrefixComplete(Exception):
    pass

def record(method):
    def install(policy,*args,**kwargs):
        result=method(policy,*args,**kwargs)
        original=policy.update
        def step(sample,frames):
            targets=original(sample,frames)
            if condition=='stock-prefix' and result:
                raise PrefixComplete
            snapshots.append((sample.time,policy.phase,rotation(policy.odometry.quat)[2].copy()))
            return targets
        policy.update=step
        if condition!='stock':
            changes.append(result)
        return result
    return install

condition=args.condition
if condition=='stock':
    onboard_hatch_withdrawal.enable_hatch_withdrawal=record(onboard_hatch_withdrawal.enable_hatch_withdrawal)
else:
    from sim_kitting.fullstack import onboard_dock_attitude
    onboard_dock_attitude.head_correction=record(onboard_dock_attitude.head_correction)

try:
    receipt=onboard_replay.replay(folder)
except PrefixComplete:
    assert condition=='stock-prefix'
    evidence=dict(run=folder.name,matching_stock_ticks_before_first_correction=len(snapshots),
                  last_time_s=float(snapshots[-1][0]),first_correction=changes[0][0],
                  motor_commands_and_gains_matched_at_every_preceding_tick=True)
    (study/('prefix-'+folder.name+'.json')).write_text(json.dumps(evidence,indent=2)+'\n')
    sys.exit(0)
assert condition!='stock-prefix' and receipt['passed'] and receipt['max_command_delta']==0
if condition=='candidate':
    (folder/'sensor-replay.json').write_text(json.dumps(receipt,indent=2)+'\n')
score=json.loads((folder/'onboard-score.json').read_text())
orig=score['provenance']['vision'].get('dock_attitude',[])
if changes:
    assert changes[0]==orig, 'Optical corrections differed in archive replay'
# The controller and replay have finished. Independent ground truth is used only from this point.
world=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); data=mujoco.MjData(world)
with np.load(folder/'trajectory.npz') as trace:
    rows=[]
    for i,(t,phase,g) in enumerate(snapshots):
        assert abs(t-trace['time'][i])<1.e-5
        if phase not in ('preinsert','insert','lower','open','withdraw'):continue
        data.qpos[:]=trace['qpos'][i];mujoco.mj_kinematics(world,data)
        real=data.body('pelvis').xmat.reshape(3,3)[2]
        rows.append((t,float(np.degrees(np.arccos(np.clip(g@real,-1,1))))))
report=dict(run=folder.name,receipt=receipt,corrections=orig,enabled_phases_samples=len(rows),median_abs_attitude_error_deg=float(np.median([e for t,e in rows])) if rows else None,p95_attitude_error_deg=float(np.percentile([e for t,e in rows],95)) if rows else None)
(study/('attitude-'+folder.name+'.json')).write_text(json.dumps(report,indent=2)+'\n')
print(folder.name,len(orig),len(rows),report['median_abs_attitude_error_deg'],flush=True)
