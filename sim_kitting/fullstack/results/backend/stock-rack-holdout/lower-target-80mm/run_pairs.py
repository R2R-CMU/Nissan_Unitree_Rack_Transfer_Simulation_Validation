"""Three preregistered paired head-camera trials on lower receiving shelves."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from sim_kitting.fullstack.compact_cell import cell
from sim_kitting.fullstack.onboard_campaign import run_in_slot
from sim_kitting.fullstack.onboard_trials import HERE, fingerprints
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners

study=Path(__file__).resolve().parent;root=HERE/'results/onboard';plan=json.loads((study/'protocol.json').read_text())
phases=['walk_to_source','reach_pre','enter','reach','close','lift','extract','inspect_load','carry','orient_payload','preinsert','insert','lower','open','withdraw','finished']
def read(path):return json.loads(path.read_text())
def save(path,data):
    temp=path.with_suffix('.next');temp.write_text(json.dumps(data,indent=2)+'\n');os.replace(temp,path)
def values(s):return np.fromstring(s,sep=' ')
def opt(value):
    if isinstance(value,list):return [opt(v) for v in value]
    if isinstance(value,str):return str(value).replace('/onboard-frozen-stock-pilot-am/','/$PROJECT/').replace('/onboard-frozen-lower-ar/','/$PROJECT/')
    return value
def compare_scene(old,new):
    a=ET.parse(old/'scene.xml');b=ET.parse(new/'scene.xml')
    steps=[]
    for side in ['source','target']:
        before=a.find(f'.//body[@name="{side}_cart"]');after=b.find(f'.//body[@name="{side}_cart"]')
        assert before.attrib==after.attrib
        A=list(before);B=list(after);assert len(A)==len(B)
        for left,right in zip(A,B):
            la,ra=left.attrib,right.attrib;name=la.get('name','')
            assert left.tag==right.tag
            if side=='source' or any(key in name for key in ('tire_','rim_','axle_')):
                assert la==ra,(name,la,ra)
            if name.startswith('target_cell'):
                assert {k:v for k,v in la.items() if k!='pos'}=={k:v for k,v in ra.items() if k!='pos'}
                delta=values(ra['pos'])-values(la['pos']);np.testing.assert_allclose(delta,[0,0,-.08],atol=2e-8)
                if name.endswith('shelf'):steps.append([name,round(values(la['pos'])[2]+values(la['size'])[2],3),round(values(ra['pos'])[2]+values(ra['size'])[2],3)])
        for before_core,after_core in [('crossmember_0_0','crossmember_0_0'),('side_rail_0_0','side_rail_0_0')]:
            assert before.find(f'geom[@name="{side}_{before_core}"]').attrib==after.find(f'geom[@name="{side}_{after_core}"]').attrib
    corner=surveyed_tag_corners();tags=[]
    for key in [*range(190,195),202,204,206,*range(330,345),*range(196,201),*range(300,315)]:
        name=('onboard_tag_' if key>=300 or 196<=key<=200 else 'dock_tag_')+str(key)
        g0=a.find(f'.//geom[@name="{name}"]');g1=b.find(f'.//geom[@name="{name}"]')
        p0=values(g0.get('pos'));p1=values(g1.get('pos'));shift=-.08 if key in {*range(190,195),202,204,206,*range(330,345)} else 0.
        np.testing.assert_allclose(p1-p0,[0,0,shift],atol=2e-8)
        np.testing.assert_allclose(np.mean(corner[key],axis=0),p1,atol=4e-5)
        tags.append(key)
    for n in range(1,16):
        part=f'part_{n:02d}'
        l=a.find(f'.//body[@name="{part}"]');r=b.find(f'.//body[@name="{part}"]')
        assert ET.tostring(l)==ET.tostring(r),part
    assert len(steps)==15
    return {'target_shelf_tops_m':steps,'matching_surveyed_markers':tags,'source_and_stock_identical':True,'stationary_chassis_and_wheels_identical':True}
def snapshot(score):
    o=score['by_order'][0];ph=[e['phase'] for e in score['provenance']['vision']['events'] if 'phase' in e]
    progress=max((phases.index(p) for p in ph if p in phases),default=0)
    return {'run':score['run_id'],'accepted':o['accepted'],'unaided':bool(o['accepted'] and not o['operator_intervention']),'help':o['operator_intervention'],'drop':o['drop'],'stop':score['stop'],'source':o['source'],'destination':o['destination'],'highest_phase':phases[progress],'highest_phase_number':progress,'supported':o['in_assigned_pocket'],'sim_seconds':score['sim_seconds'],'successful_cycle_seconds':o['cycle_seconds'] if o['accepted'] and not o['operator_intervention'] else None,'pos_error_mm':o['position_error_mm'],'lift_m':o['lift_m'],'url':'http://100.122.29.80:8770/history?run='+score['run_id']+'&camera=policy-head&time=0'}
def main():
    start=time.monotonic();audit=HERE/'results/onboard-audit.json'
    while not audit.exists():
        if time.monotonic()-start>1500:raise RuntimeError('Fresh boundary certificate did not arrive')
        time.sleep(3)
    cert=read(audit);assert cert['passed'] and cert['source_hashes']==fingerprints()
    orders=list(plan['orders']);pairs=[]
    for order in orders:
        source=order['source'];seed=order['seed'];suffix=f"{seed}-head-rgbd-s{source:02d}"
        control=root/(plan['reference_cohort']+'-'+suffix);candidate=root/(plan['cohort']+'-'+suffix)
        while (root/'.station.json').exists() and read(root/'.station.json').get('status') in ('running','queued','rendering'):time.sleep(2)
        run_in_slot(candidate,'head-rgbd',seed,source,plan['cohort'],1)
        c=read(control/'onboard-score.json');n=read(candidate/'onboard-score.json')
        assert c['initial_pose']==n['initial_pose'] and c['profile']==n['profile']=='head-rgbd'
        assert n['provenance']['code_sha256']==cert['source_hashes'] and n['provenance']['audit_passed']
        assert n['hardware']['physics_device']==c['hardware']['physics_device']
        assert not n['provenance']['vision']['camera_captures'].get('wrist',0)
        proof=compare_scene(control,candidate)
        assert n['by_order'][0]['destination']==order['destination']
        a,b=snapshot(c),snapshot(n)
        pair={'original':a,'lowered':b,'successful_cycle_difference_s':None,'identical_initial_poses':True,'geometry':proof}
        if a['unaided'] and b['unaided']:pair['successful_cycle_difference_s']=b['successful_cycle_seconds']-a['successful_cycle_seconds']
        pairs.append(pair)
        if len(pairs)==len(plan['orders']):
            benefit=any(r['lowered']['unaided'] or (r['lowered']['supported'] and not r['original']['supported']) or (r['lowered']['highest_phase_number']>=8 and r['lowered']['highest_phase_number']>r['original']['highest_phase_number']) for r in pairs)
            if benefit:orders.append(plan['conditional_regression'])
        save(study/'pairs.json',{'plan':plan,'total_scheduled':len(orders),'terminal_pairs':len(pairs),'pairs':pairs})
        print('Saved',candidate.name,b['unaided'],b['stop'],b['sim_seconds'],flush=True)
if __name__=='__main__':main()
