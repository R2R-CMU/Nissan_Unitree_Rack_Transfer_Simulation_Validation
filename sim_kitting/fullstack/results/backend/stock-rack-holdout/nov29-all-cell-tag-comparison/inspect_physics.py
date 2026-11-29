"""Inspect saved trajectories after scoring and check the exact code and camera inventory."""
import importlib.util
import json
from pathlib import Path
import time
import mujoco
import numpy as np

study=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('drop_audit',study.parents[3]/'onboard_drop_audit.py')
drops=importlib.util.module_from_spec(spec)
spec.loader.exec_module(drops)
read=lambda p:json.loads(p.read_text())
plan=read(study/'protocol.json')
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
out=study/'physics-checks.json'
results=read(out) if out.exists() else {}
while len(results)<15:
    for o in plan['orders']:
        s,d,seed=o['source'],o['destination'],o['seed'];key=f'D{d:02d}'
        if key in results:continue
        pair=[]
        for cohort in (plan['baseline'],plan['cohort']):
            run=root/f'{cohort}-{seed}-head-rgbd-s{s:02d}'
            if not (run/'onboard-score.json').exists():break
            score=read(run/'onboard-score.json');pr=score['provenance'];v=pr['vision'];order=score['by_order'][0]
            assert score['cohort']==cohort and score['profile']=='head-rgbd'
            assert (s,d)==(order['source'],order['destination'])
            assert pr['audit_passed'] and pr['physics_resets']==0 and set(v['camera_captures'])=={'head'} and v['gait']=='sonic-aisle'
            assert pr['code_sha256']==read(Path.home()/'.local/share/reel-to-real'/('onboard-frozen-stock-pilot-am' if cohort==plan['baseline'] else 'onboard-frozen-stock-tags94-ba')/'sim_kitting/fullstack/results/onboard-audit.json')['source_hashes']
            pair.append((run,pr,order))
        if len(pair)!=2:continue
        original,variant=[pr for _,pr,_ in pair]
        assert original['policy_options']==variant['policy_options']
        diffs=sorted(k for k in original['code_sha256'] if original['code_sha256'][k]!=variant['code_sha256'][k])
        assert diffs==['onboard_hatch_source.py','onboard_labels.py','onboard_top_empty.py','onboard_vision.py']
        data=dict(source=s,destination=d,seed=seed,changed_code_files=diffs,policy_options=original['policy_options'])
        for arm,(run,pr,order) in zip(('baseline','reduced'),pair):
            drop=None
            if order['drop']:
                m=mujoco.MjModel.from_xml_path(str(run/'scene.xml'))
                with np.load(run/'trajectory.npz') as frames:
                    drop=drops.first_drop(m,{k:frames[k] for k in ('time','qpos','phase','order_index')},0,s)
            data[arm]=dict(run=run.name,trajectory_sha256=pr['trajectory_sha256'],score_drop=bool(order['drop']),
                           evidence_of_drop=drop,head_captures=pr['vision']['camera_captures']['head'],physics_resets=pr['physics_resets'])
        results[key]=data
        tmp=out.with_suffix('.tmp');tmp.write_text(json.dumps(results,indent=2)+'\n');tmp.replace(out)
        print('Checked',key,flush=True)
    if len(results)<15:time.sleep(5)
