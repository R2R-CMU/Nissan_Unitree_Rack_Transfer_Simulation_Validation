"""Audit the original 15-cell rack, replay each command, and score physical contacts."""
from collections import Counter
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

from sim_kitting.fullstack.onboard_trials import HERE,fingerprints

study=Path(__file__).resolve().parent
helper=study/'contact_reference.py' if (study/'contact_reference.py').is_file() else study.parent/'guide-retention/full-source/verify.py'
spec=importlib.util.spec_from_file_location('contact_reference',helper)
contact=importlib.util.module_from_spec(spec)
spec.loader.exec_module(contact)
get=lambda p:json.loads(p.read_text())
def dump(name,body):
    path=study/name; tmp=path.with_suffix('.pending')
    tmp.write_text(json.dumps(body,indent=2)+'\n')
    tmp.replace(path)
def rack_shape(path):
    tree=ET.parse(path)
    return {g.get('name'):dict(g.attrib) for side in ('source_cart','target_cart')
            for g in tree.find(f'.//body[@name="{side}"]').findall('geom') if '_cell' in g.get('name','')}

plan=get(study/'protocol.json')
root=HERE/'results/onboard'
baseline=rack_shape(root/plan['reference']/'scene.xml')
signature=fingerprints()
assert len(baseline)==140 and len({o['source'] for o in plan['orders']})==15
prior=set(plan['previously_completed_sources'])
orders=sorted(plan['orders'],key=lambda o:o['source'] not in prior)
rows=[]
for order in orders:
    source=order['source'];seed=order['seed']
    folder=root/f"{plan['cohort']}-{seed}-{plan['profile']}-s{source:02d}"
    while not (folder/'onboard-score.json').is_file():time.sleep(2)
    if not (folder/'sensor-replay.json').is_file():
        with (folder/'independent-replay.log').open('w') as log:
            subprocess.run([sys.executable,'-m','sim_kitting.fullstack.onboard_replay',str(folder)],check=True,stdout=log,stderr=subprocess.STDOUT)
    score=get(folder/'onboard-score.json');o=score['by_order'][0]; replay=get(folder/'sensor-replay.json')
    assert score['seed']==seed and score['profile']==plan['profile'] and score['cohort']==plan['cohort']
    assert o['attempted'] and (o['source'],o['destination'])==(source,order['destination'])
    assert score['provenance']['audit_passed'] and score['provenance']['code_sha256']==signature
    assert score['provenance']['vision']['camera_captures'].get('wrist',0)==0
    assert replay['passed'] and replay['max_command_delta']==0 and replay['dark_camera_replay']['tag_fixes']==0
    assert rack_shape(folder/'scene.xml')==baseline
    phys=contact.check_sim(folder)
    succeeded=o['accepted'] and not o['operator_intervention']
    row=dict(source=source,destination=o['destination'],part=o['family'],seed=seed,run=folder.name,
             previously_scored=source in prior,success=succeeded,drop=o['drop'],help=o['operator_intervention'],
             result=o['stop'],cycle_s=o['cycle_seconds'] if succeeded else None,stop_seconds=score['sim_seconds'],
             initial_robot=score['initial_pose']['robot'],initial_part=o['initial_pose'],hardware=score['hardware'],
             training=score['training_episodes'],physical=phys,matched_rack_cell_solids=len(baseline),
             replay={k:replay[k] for k in ('passed','ticks','checked_exposures','max_command_delta','dark_camera_replay')},
             station='http://100.122.29.80:8770/history?run='+folder.name)
    rows.append(row)
    dump('results.json',dict(planned=15,scored=len(rows),successes=sum(r['success'] for r in rows),
         drops=sum(r['drop'] for r in rows),help=sum(r['help'] for r in rows),
         successful_cycles_s=[r['cycle_s'] for r in rows if r['success']],orders=sorted(rows,key=lambda r:r['destination'])))
    print(folder.name,o['stop'],o['drop'],flush=True)
