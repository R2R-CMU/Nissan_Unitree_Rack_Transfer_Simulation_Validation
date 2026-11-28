"""Run the production wrist placement check on original sensor packets and fixed calibration."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from types import MethodType, SimpleNamespace
import json
import sys
import cv2
import mujoco
import numpy as np

from sim_kitting.fullstack.compact_cell import cell
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_state import calibration_model
from sim_kitting.fullstack.onboard_vision import CameraFrame
from sim_kitting.fullstack.onboard_wrist_seat import WristSeatInspectionPolicy

cv2.setNumThreads(1)
root=Path('sim_kitting/fullstack/results/onboard')
names=('inspection-d-4187464910-head-wrist-rgbd-s02','inspection-d-2625981690-head-wrist-rgbd-s05')
results=[]
for name in names:
    folder=root/name
    manifest=json.loads((folder/'summary.json').read_text())['orders'][0]
    goal=cell('target',manifest['target']); goal[2]+=.072
    family=manifest['family']; assert family=='lh_upper_b_pillar'
    # This calibration constructor removes all movable workpieces, racks, and scenery.
    model=calibration_model((folder/'scene.xml').read_text()); data=mujoco.MjData(model)
    mujoco.mj_forward(model,data)
    camera=model.camera('grasp_face_depth')
    assert model.cam_bodyid[camera.id] == model.site_bodyid[model.site('grasp_center').id]
    assert not any((model.body(i).name or '').startswith('part_') for i in range(model.nbody))
    def new_policy(serial):
        p=SimpleNamespace(cameras=('head','wrist'),part_type=family,tool_id=model.site('grasp_center').id,
            data=data,orders=[{'serial':serial}],order_index=0,release_samples=[],release_last_exposure=-np.inf,
            last_release_fix=-np.inf,fixes=Counter(),dest=goal,place_rotation=placement_rotation(family))
        p._release_observation=MethodType(WristSeatInspectionPolicy._release_observation,p)
        return p
    correct=new_policy(manifest['unit']); wrong=new_policy('part_15')
    phases=json.loads((folder/'onboard-score.json').read_text())['provenance']['vision']['events']
    # Only controller's own historical phase gates are read. The assessor's score is read after decisions.
    withdraw=next(e['t'] for e in phases if e.get('phase')=='withdraw')
    verify=next(e['t'] for e in phases if e.get('phase')=='finished')
    sensors=folder/'sensors'; index=json.loads((sensors/'exposures.json').read_text())
    raw=np.load(folder/'trajectory.npz',allow_pickle=False)
    stamps=raw['time']; joint_samples=raw['qpos']
    # Floating base, object freejoints, velocities, contacts and score are inaccessible to this replay.
    address=model.jnt_qposadr[model.actuator_trnid[:,0]]
    assert address.min()>=7
    head_index={k['t']:k for k in index if k['camera']=='head'}
    rows=[]
    for item in index:
        stamp=item['t']
        if item['camera']!='wrist' or stamp<withdraw: continue
        rgb=cv2.cvtColor(cv2.imread(str(sensors/item['rgb'])),cv2.COLOR_BGR2RGB)
        depth=np.load(sensors/item['depth'])['depth']
        assert sha256(rgb.tobytes()).hexdigest()==item['rgb_sha256']
        assert sha256(np.ascontiguousarray(depth).tobytes()).hexdigest()==item['depth_sha256']
        head=head_index[stamp]
        head_rgb=cv2.cvtColor(cv2.imread(str(sensors/head['rgb'])),cv2.COLOR_BGR2RGB)
        head_depth=np.load(sensors/head['depth'])['depth']
        assert sha256(head_rgb.tobytes()).hexdigest()==head['rgb_sha256']
        assert sha256(np.ascontiguousarray(head_depth).tobytes()).hexdigest()==head['depth_sha256']
        nearest=np.argmin(np.abs(stamps-stamp))
        assert abs(stamps[nearest]-stamp)<.00001
        data.qpos[address]=joint_samples[nearest,address]
        mujoco.mj_forward(model,data)
        for p in (correct,wrong):
            p.clock=stamp
            p.camera_frames={'wrist':CameraFrame(rgb,depth,float(camera.fovy[0]),'wrist',stamp),
                             'head':CameraFrame(head_rgb,head_depth,float(model.camera('g1_head_rgb').fovy[0]),'head',stamp)}
            old=len(p.release_samples); count=p.fixes['wrist_relative_placement']
            InspectionPolicy._track_released(p)
            p.stable=bool(OnboardPolicy._placement_stable(p) and stamp-p.last_release_fix<1.25)
            if p is correct:
                paired=p.fixes['wrist_relative_placement']>count
                valid=len(p.release_samples)>old
        rows.append(dict(t=stamp,phase='verify' if stamp>=verify else 'withdraw',
                         measured=paired,sample=valid,stable=correct.stable,wrong_serial_stable=wrong.stable))
    scored=json.loads((folder/'onboard-score.json').read_text())['by_order'][0]
    outcome=dict(run=name,original_score={k:scored.get(k) for k in ('accepted','position_error_mm','angular_error_deg','dropped')},
                 paired=sum(row['measured'] for row in rows),valid=sum(row['sample'] for row in rows),
                 first_eligible=next((r['t'] for r in rows if r['stable'] and r['phase']=='verify'),None),
                 wrong_serial_accepted=any(r['wrong_serial_stable'] for r in rows),
                 rows=rows)
    results.append(outcome)
    print({k:v for k,v in outcome.items() if k!='rows'},flush=True)
assert results[0]['first_eligible'] and results[1]['first_eligible'] is None
assert not any(r['wrong_serial_accepted'] for r in results)
Path(sys.argv[1]).write_text(json.dumps(results,indent=2)+'\n')
