"""Pair top pocket tests by robot and part starts, with unchanged complete rack geometry."""
import hashlib
import importlib.util
import json
from pathlib import Path
from xml.etree import ElementTree as ET

from sim_kitting.fullstack.onboard_trials import HERE,fingerprints

study=Path(__file__).resolve().parent
helper=study/'contact_reference.py' if (study/'contact_reference.py').is_file() else study.parent.parent/'guide-retention/full-source/verify.py'
spec=importlib.util.spec_from_file_location('independent_contact_check',helper); ck=importlib.util.module_from_spec(spec);spec.loader.exec_module(ck)
get=lambda p:json.loads(p.read_text())
base=HERE/'results/onboard'
plan=get(study/'protocol.json')
def geometry(path):
    scene=ET.parse(path)
    return {side:ET.tostring(scene.find(f'.//body[@name="{side}"]'),encoding='unicode') for side in ('target_cart','source_cart')}
result=[]
for spec in plan['orders']:
    root=base/f"{plan['reference_cohort']}-{spec['seed']}-head-rgbd-s02"
    trial=base/f"{plan['cohort']}-{spec['seed']}-head-rgbd-s02"
    original=get(root/'onboard-score.json');new=get(trial/'onboard-score.json')
    assert original['initial_pose']==new['initial_pose'] and geometry(root/'scene.xml')==geometry(trial/'scene.xml')
    assert new['provenance']['code_sha256']==fingerprints() and new['provenance']['audit_passed']
    assert not new['provenance']['vision']['camera_captures'].get('wrist',0)
    row={'seed':spec['seed'],'all_stock_and_robot_initial_poses_equal':True,'both_complete_racks_identical':True,'cases':{}}
    for condition,folder,score in [('stock',root,original),('candidate',trial,new)]:
        optics=get(study/('attitude-'+folder.name+'.json'));receipt=optics['receipt']
        assert receipt['passed'] and receipt['max_command_delta']==0
        phys=ck.check_sim(folder)
        o=score['by_order'][0]
        row['cases'][condition]=dict(physical=phys,median_attitude_error_deg=optics['median_abs_attitude_error_deg'],p95_attitude_error_deg=optics['p95_attitude_error_deg'],enabled_phase_samples=optics['enabled_phases_samples'],optical_adjustments=len(optics['corrections']),replayed_ticks=receipt['ticks'],checked_head_frames=receipt['checked_exposures'],hardware=score['hardware'],training=score['training_episodes'],cycle_s=o['cycle_seconds'] if o['accepted'] and not o['operator_intervention'] else None,station='http://100.122.29.80:8770/history?run='+folder.name)
    row['prefix_parity']=get(study/('prefix-'+root.name+'.json'))
    result.append(row)
(study/'results.json').write_text(json.dumps(result,indent=2)+'\n')
