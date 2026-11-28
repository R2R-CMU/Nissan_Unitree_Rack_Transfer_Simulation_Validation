from pathlib import Path
import json,hashlib
import xml.etree.ElementTree as ET
r=Path('sim_kitting/fullstack/results/onboard')
runs={'original_archive':'receiver-l-1059548187-head-rgb-s03','new_on_unmodified_receiver':'hatch-original-ak-1059548187-head-rgbd-s03','new_on_modified_receiver':'hatch-withdraw-aj-1059548187-head-rgbd-s03'}
def faces(nodes):return {g.get('name'):sorted(g.attrib.items()) for g in nodes if g.get('type')=='box' and g.get('contype')=='8'}
def summarize(name):
 path=r/name/'scene.xml';root=ET.parse(path)
 f=faces(root.iter('geom'))
 return {'source':{k:v for k,v in f.items() if k.startswith('source_')},'target':{k:v for k,v in f.items() if k.startswith('target_')},'sha':hashlib.sha256(path.read_bytes()).hexdigest()}
scenes={k:summarize(v) for k,v in runs.items()};old=scenes['original_archive'];ak=scenes['new_on_unmodified_receiver'];aj=scenes['new_on_modified_receiver']
assert old['source']==ak['source']==aj['source'] and old['target']==ak['target']
changed=[k for k in sorted(ak['target'].keys() | aj['target'].keys()) if ak['target'].get(k)!=aj['target'].get(k)]
assert len(changed)==5 and all(k.startswith('target_cell03_') for k in changed)
a=Path.home()/'.local/share/reel-to-real/onboard-frozen-hatch-withdraw-aj/sim_kitting/fullstack';b=Path.home()/'.local/share/reel-to-real/onboard-frozen-hatch-original-ak/sim_kitting/fullstack'
code={}
for n in ('onboard_hatch_source.py','onboard_hatch_withdrawal.py','onboard_top_empty.py','onboard_look_stance.py','onboard_recovery.py','physics.py','onboard_labels.py','onboard_state.py','sonic_transfer.py'):
 assert (a/n).read_bytes()==(b/n).read_bytes()
 code[n]=hashlib.sha256((a/n).read_bytes()).hexdigest()
report=dict(runs=runs,original_and_tested_source_identical=True,original_and_AK_destination_identical=True,only_changed_AJ_shapes=changed,source_shapes=len(ak['source']),destination_shapes=len(ak['target']),identical_runtime_modules=code,scene_hashes={k:v['sha'] for k,v in scenes.items()})
Path('/tmp/r2r-hatch-fixture-proof.json').write_text(json.dumps(report,indent=2)+'\n')
print(report['only_changed_AJ_shapes'],report['source_shapes'],report['destination_shapes'])
