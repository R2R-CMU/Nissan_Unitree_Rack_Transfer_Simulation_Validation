"""One fresh scene per source cell, preserving the team station's experiment capacity."""
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

from sim_kitting.fullstack.onboard_campaign import frozen_revision, scene_seed
from sim_kitting.fullstack.onboard_trials import HERE, fingerprints, policy_options

COHORT='stock-pilot-am'
BLOCK=62491137
PROFILE='head-rgbd'
# S01, S02, S03, S13 and S04 feed D01–D05, respectively.
SOURCES=(13,4,2,3,1,5,6,7,8,9,10,11,12,14,15)
root=HERE/'results/onboard'
study=root.parent/'backend/stock-rack-holdout'
study.mkdir(parents=True, exist_ok=True)
lease=Path.home()/'.cache/reel-to-real/onboard-gpu/1'

def write_atomic(path,value):
    tmp=path.with_suffix('.pending')
    tmp.write_text(json.dumps(value,indent=2)+'\n')
    tmp.replace(path)

def team_busy():
    state=root/'.station.json'
    return state.exists() and json.loads(state.read_text()).get('status') in ('queued','running','rendering')

def rack_shapes(path):
    xml=ET.parse(path)
    shape={}
    for side in ('source_cart','target_cart'):
        cart=xml.find(f'.//body[@name="{side}"]')
        for g in cart.findall('geom'):
            name=g.get('name','')
            if '_cell' in name:
                shape[name]={key:g.get(key,'') for key in ('type','size','pos','quat','euler','contype','conaffinity')}
    assert len(shape)>100
    return shape

def main():
    audit=json.loads((HERE/'results/onboard-audit.json').read_text())
    assert audit['passed'] and audit['source_hashes']==fingerprints()
    assert policy_options()['original_d03_receiver'] and not policy_options()['hatch_flange_clearance']
    frozen_revision(root,COHORT)
    plan={'cohort':COHORT,'seed_block':BLOCK,'mode':'independent full-source attempts, untouched pilot rack',
          'profile':PROFILE,'trials':[{ 'source':s,'seed':scene_seed(BLOCK,s)} for s in SOURCES],
          'hardware':'RTX 5090 physics, CPU controller','evidence':'sensor-only runtime, independent physical scoring',
          'reference':'inspection-d-1059548187-head-rgbd-s03','options':policy_options()}
    assert len({t['seed'] for t in plan['trials']})==15
    manifest=study/'protocol.json'
    if manifest.exists():
        assert json.loads(manifest.read_text())==plan
    else:
        write_atomic(manifest,plan)
    reference=rack_shapes(root/plan['reference']/'scene.xml')
    rows=[]
    for t in plan['trials']:
        source,seed=t['source'],t['seed']
        folder=root/f'{COHORT}-{seed}-{PROFILE}-s{source:02d}'
        scorefile=folder/'onboard-score.json'
        if not scorefile.exists():
            while True:
                if not team_busy():
                    with lease.open('a') as slot:
                        try:
                            fcntl.flock(slot,fcntl.LOCK_EX|fcntl.LOCK_NB)
                        except BlockingIOError:
                            pass
                        else:
                            if not team_busy():
                                print('Starting',source,seed,flush=True)
                                subprocess.run([sys.executable,'-u','-m','sim_kitting.fullstack.onboard_trials',
                                                str(folder),'--profile',PROFILE,'--seed',str(seed),
                                                '--source',str(source),'--cohort',COHORT],check=True,pass_fds=(slot.fileno(),))
                                break
                time.sleep(2)
        score=json.loads(scorefile.read_text())
        assert score['profile']==PROFILE and score['seed']==seed and score['cohort']==COHORT
        assert score['requested']==1 and score['provenance']['audit_passed'] and score['provenance']['code_sha256']==audit['source_hashes']
        assert score['provenance']['vision']['camera_captures'].get('wrist',0)==0
        assert rack_shapes(folder/'scene.xml')==reference, f'Different source or destination fixture in {folder.name}'
        o=score['by_order'][0]
        assert o['source']==source
        rows.append(dict(source=source,destination=o['destination'],part=o['family'],run=folder.name,seed=seed,
                         attempted=o['attempted'],placed_unaided=o['accepted'] and o['operator_intervention'] is False,
                         dropped=o['drop'],needed_help=o['operator_intervention'],stop=o['stop'],sim_seconds=score['sim_seconds'],
                         cycle_seconds=o['cycle_seconds'] if o['accepted'] and not o['operator_intervention'] else None,
                         wall_seconds=score['wall_seconds'],gpu=score['hardware'].get('physics_device'),
                         compute=score['hardware'].get('inference_device'),training=score['training_episodes'],
                         playback='/onboard?trial='+folder.name+'&camera=policy-head',stock_fixtures_match=True))
        write_atomic(study/'independent-results.json',dict(planned=15,terminal=len(rows),cases=rows))
        print('Terminal',source,o['stop'],flush=True)

if __name__=='__main__':
    with (study/'sweep.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        main()
