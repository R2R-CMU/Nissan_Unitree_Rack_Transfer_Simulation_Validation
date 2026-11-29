"""Audit both physical conditions. The controller never sees this evidence."""
from collections import Counter
from pathlib import Path
import json
import sys

study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/'nov29-head-rgb-min-tags'))
from audit import measure
from worker import runs

read=lambda p:json.loads(p.read_text())


def compare(variant):
    scope=study/'redistributed' if variant=='spread' else study
    plan=read(scope/'protocol.json')
    keep=read(scope/'selected.json')['kept_ids'] if variant=='spread' else plan['kept_ids']
    full=plan['existing_ids'] if variant=='spread' else plan['installed_ids']
    from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
    assert sorted(surveyed_tag_corners())==keep
    out=scope/'pair-scores';out.mkdir(exist_ok=True)
    for case in plan['cases']:
        done=out/f"{case['seed']}.json"
        if done.exists():continue
        targets=[runs/f"{plan[k]}-{case['seed']}-head-rgb-s{case['source']:02d}" for k in ('control','candidate')]
        if any(not (p/'sensor-replay.json').is_file() for p in targets):continue
        a,b=map(measure,targets)
        for k in ('seed','initial_pose','part_initial_pose','initial_state_hash','physical','policy_options','vision_proprioception','gait','training'):
            assert a[k]==b[k],k
        assert a['score']['family']==b['score']['family']==case['family']
        assert a['score']['source']==b['score']['source']==case['source']
        assert a['score']['destination']==b['score']['destination']==case['destination']
        assert a['ids']==full and b['ids']==keep
        assert b['floor_seen_exposures']==0 and b['wrist_frames']==a['wrist_frames']==0
        changed=[k for k in a['code_hashes'] if a['code_hashes'][k]!=b['code_hashes'].get(k)]
        assert len(changed)==1 and changed[0].endswith('onboard_vision.py'),changed
        for p,v in zip(targets,(a,b)):
            fixtures=read(p/'onboard-score.json')
            assert fixtures['requested']==1 and fixtures['attempted']==1 and fixtures['provenance']['physics_resets']==0
            v['phases']=list(dict.fromkeys(event['phase'] for event in fixtures['provenance']['vision']['events'] if 'phase' in event))
        file=done.with_suffix('.writing')
        file.write_text(json.dumps({**case,'changed_source':changed,'control':a,'candidate':b},indent=2,default=int,allow_nan=False)+'\n')
        file.replace(done)
    print(scope.name,len(list(out.glob('*.json'))),'/',len(plan['cases']),flush=True)

if __name__=='__main__':compare(sys.argv[1])
