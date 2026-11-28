"""Collect the complete trials and the two matched incoming-state comparisons."""
from pathlib import Path
from urllib.request import Request,urlopen
import json,sys,xml.etree.ElementTree as ET
study=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
base='http://100.122.29.80:8770'
def cart(path):
    tree=ET.parse(path);found={}
    for k in ('source_cart','target_cart'):
        node=tree.find(f'.//body[@name="{k}"]')
        for g in node.findall('geom'):
            if '_cell' in g.get('name',''):found[g.get('name')]=g.attrib
    return found
runs=[]
for seed in (2946971498,170171903):
    name=f'stock-bpillar-aq2-{seed}-head-rgbd-s02';folder=root/name
    if not (folder/'onboard-score.json').exists():continue
    s=json.loads((folder/'onboard-score.json').read_text());v=s['provenance']['vision'];o=s['by_order'][0]
    ref=cart(root/'stock-pilot-am-2946971498-head-rgbd-s02'/'scene.xml')
    assert len(ref)>100 and ref==cart(folder/'scene.xml')
    assert s['profile']=='head-rgbd' and 'wrist' not in [k for k,vv in v['camera_captures'].items() if vv]
    with urlopen(Request(base+'/api/whole-body/video/onboard-'+name+'/policy-head',headers={'Range':'bytes=0-1'}),timeout=12) as r:
        assert r.status==206 and len(r.read(2))==2
    ev=[e for e in v['events'] if 'stock_pillar' in str(e.get('event',''))]
    rec=folder/'sensor-replay.json';film=folder/'recordings-final/film-verified.json'
    runs.append(dict(run=name,head=base+'/onboard?trial='+name+'&camera=policy-head',stock_cart_shapes_matched=len(ref),
                     score=o,seconds=s['sim_seconds'],camera_count=v['camera_captures'],training_episodes=s['training_episodes'],
                     devices=s['hardware'],motion_events=ev,approach_readings=v.get('pillar_approach',[]),all_blender_angles=film.exists(),
                     exact_motor_replay=json.loads(rec.read_text()) if rec.exists() else None))
(study/'full-source-results.json').write_text(json.dumps(runs,indent=2)+'\n')
for r in runs:print(r['run'],r['score']['stop'],r['motion_events'],r['score']['lift_m'])
