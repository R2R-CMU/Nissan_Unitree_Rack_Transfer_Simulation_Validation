"""Verify original physical rig, frozen sensor/command replay, face dots and per-run score."""
from pathlib import Path
import json
import sys
from hashlib import sha256
from xml.etree import ElementTree
study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/'nov29-surface-cues'))
from compare import measure,inventory

def run(control,candidate,output):
    a,b=(measure(folder) for folder in (control,candidate))
    for key in ('ids','initial_state_hash','initial_pose','part_initial_pose','physical','seed','training','policy_options','vision_proprioception','gait'):
        assert a[key]==b[key],key
    assert len(a['ids'])==13 and a['score']['family']==b['score']['family']=='lh_upper_b_pillar'
    assert (control/'work-order.json').read_bytes()==(candidate/'work-order.json').read_bytes()
    changed=sorted(k for k in a['code_hashes'] if a['code_hashes'][k]!=b['code_hashes'].get(k))
    assert changed==['onboard_vision.py']
    f1,f2=inventory(control),inventory(candidate)
    assert f1=={'posts':45,'raised_balls':45,'small_face_dots':60,'face_paint':30}
    assert f2=={**f1,'posts':0,'raised_balls':0}
    for folder in (control,candidate):
        root=ElementTree.parse(folder/'robot-calibration.xml')
        assert root.find(".//body[@name='pelvis']") is not None and not any(n.get('name','').startswith('part_') for n in root.iter('body'))
    for entry in (a,b):
        assert entry['floor_seen_exposures']==entry['depth_frames']==entry['wrist_frames']==0
        assert entry['replay']['dark_camera_replay']['tag_fixes']==0
    output.write_text(json.dumps({'control':a,'candidate':b,'fixtures':[f1,f2],'only_changed_source':changed,'work_order_sha256':sha256((control/'work-order.json').read_bytes()).hexdigest()},indent=2)+'\n')
    print('Paired source',a['score']['source'],'to',a['score']['destination'],a['completed'],b['completed'],a['stop'],b['stop'],flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
