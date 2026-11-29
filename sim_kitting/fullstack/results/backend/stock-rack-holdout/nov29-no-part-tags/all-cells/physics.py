"""Check frozen fingerprints, the calibrated head-camera path and scored drops in the stored trajectories."""
import importlib.util
import json
from pathlib import Path
import time
import mujoco
import numpy as np
study=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('drop_check',study.parents[4]/'onboard_drop_audit.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
get=lambda p:json.loads(p.read_text())
plan=get(study/'protocol.json')
projects=Path.home()/'.local/share/reel-to-real'
runs=projects/'latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
out=study/'physics-checks.json'
results=get(out) if out.is_file() else {}
signature={k:get(projects/('onboard-frozen-'+plan[k])/'sim_kitting/fullstack/results/onboard-audit.json')['source_hashes'] for k in ('baseline','cohort')}
assert set(signature['baseline'])==set(signature['cohort'])
assert {x for x in signature['baseline'] if signature['baseline'][x]!=signature['cohort'][x]}=={'onboard_labels.py'}
while len(results)<15:
    for o in plan['orders']:
        src,dst,seed=o['source'],o['destination'],o['seed'];slot=f'D{dst:02d}'
        if slot in results:continue
        rel=f"-{seed}-head-rgbd-s{src:02d}";base=runs/(plan['baseline']+rel);folder=runs/(plan['cohort']+rel)
        if not (folder/'onboard-score.json').is_file() or not (folder/'sensor-replay.json').is_file():continue
        scores=[get(x/'onboard-score.json') for x in (base,folder)]
        assert scores[0]['initial_pose']==scores[1]['initial_pose'] and scores[0]['provenance']['policy_options']==scores[1]['provenance']['policy_options']
        for case,s in zip(('baseline','cohort'),scores):
            pr=s['provenance'];assert pr['code_sha256']==signature[case] and pr['audit_passed'] and pr['physics_resets']==0
            assert pr['vision']['gait']=='sonic-aisle' and set(pr['vision']['camera_captures'])=={'head'}
            assert (s['by_order'][0]['source'],s['by_order'][0]['destination'],s['seed'])==(src,dst,seed)
        s=scores[1];pr=s['provenance'];o=s['by_order'][0];replay=get(folder/'sensor-replay.json')
        assert replay['passed'] and replay['max_command_delta']==0
        drop=None
        if o['drop']:
            m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
            with np.load(folder/'trajectory.npz') as data:
                drop=module.first_drop(m,{k:data[k] for k in ('time','qpos','phase','order_index')},0,src)
        results[slot]=dict(run=folder.name,source=src,destination=dst,seed=seed,baseline_trajectory=scores[0]['provenance']['trajectory_sha256'],
            trajectory_sha256=pr['trajectory_sha256'],bus_sha256=replay['robot_bus_sha256'],motor_delta=replay['max_command_delta'],capture_counts=pr['vision']['camera_captures'],
            source_change='onboard_labels.py',policy_options=pr['policy_options'],physics_resets=pr['physics_resets'],drop_evidence=drop)
        tmp=out.with_suffix('.tmp');tmp.write_text(json.dumps(results,indent=2)+'\n');tmp.replace(out)
        print('Inspected',slot,flush=True)
    if len(results)<15:time.sleep(4)
