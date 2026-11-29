"""Audit the same-seed cold starts. All workpiece states are read after terminal decisions."""
import hashlib
import json
import sys
from pathlib import Path
from xml.etree import ElementTree as ET
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_score import target_point
from experiment import cfg, study, runner

def load(path):
    return json.loads(path.read_text())

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def canonical_scene(path):
    root=ET.parse(path).getroot()
    for node in root.iter():
        for key,value in list(node.attrib.items()):
            if '/onboard-frozen-' in value:
                import re
                node.set(key,re.sub(r'/onboard-frozen-[^/]+/', '/frozen/',value))
    return hashlib.sha256(ET.canonicalize(ET.tostring(root,encoding='unicode'),strip_text=True).encode()).hexdigest()

def contacts(folder, part, dst):
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    data=mujoco.MjData(model)
    body=model.body(f'part_{part:02d}').id
    goal,_=target_point(model,body,dst-1,'back_door_finisher')
    states={}
    with np.load(folder/'trajectory.npz') as trace:
        pos0=None;last={};carry_samples=0;opposed_carry=0;first_dest=None;first_floor=None
        for t,q,phase in zip(trace['time'],trace['qpos'],trace['phase']):
            data.qpos[:]=q
            mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);mujoco.mj_collision(model,data)
            objects=data.contact.geom[:data.ncon];select=model.geom_bodyid[objects]==body
            real=select.any(axis=1)&(data.contact.dist[:data.ncon]<=0.)
            adjacent=np.where(select[real,0],objects[real,1],objects[real,0])
            names=[model.geom(int(i)).name for i in adjacent]
            bones={model.body(int(model.geom_bodyid[i])).name for i in adjacent}
            fingers=sorted({name.split('_')[2] for name in bones if name.startswith('right_hand_')})
            opposed='thumb' in fingers and bool({'index','middle'}&set(fingers))
            if pos0 is None:pos0=data.xpos[body].copy()
            if phase=='carry':
                carry_samples+=1;opposed_carry+=int(opposed)
            if first_dest is None and any(n.startswith(f'target_cell{dst:02d}_') for n in names):
                first_dest=round(float(t),3)
            if first_floor is None and 'floor' in names:first_floor=round(float(t),3)
            state=dict(t=round(float(t),3),finger_contacts=fingers,
                       opposed=opposed,part_center_to_palm_mm=round(float(np.linalg.norm(data.xpos[body]-data.site('grasp_center').xpos)*1000),1),
                       travel_from_source_mm=round(float(np.linalg.norm(data.xpos[body]-pos0)*1000),1),
                       distance_to_goal_mm=round(float(np.linalg.norm(data.xpos[body]-goal)*1000),1),other_geoms=sorted(set(names)))
            p=states.setdefault(str(phase),dict(first=state));p['last']=state
            last=state
    return dict(by_phase=states,last=last,carry_opposed_samples=opposed_carry,carry_samples=carry_samples,first_destination_contact_s=first_dest,first_floor_contact_s=first_floor)

def audit_case(folder,case):
    score=load(folder/'onboard-score.json'); proof=score['provenance'];vision=proof['vision']; replay=load(folder/'sensor-replay.json')
    assert proof['audit_passed'] and proof['physics_resets']==0 and set(vision['camera_captures'])=={'head'} and vision['gait']=='sonic-aisle'
    assert score['profile']=='head-rgbd' and score['seed']==case['seed']
    order=score['by_order'][0]
    assert (case['source'],case['destination'])==(order['source'],order['destination'])
    assert replay['passed'] and replay['max_command_delta']==0 and replay['robot_bus_sha256']==digest(folder/'robot-bus.npz')
    assert proof['trajectory_sha256']==digest(folder/'trajectory.npz')
    media=load(study/(folder.name+'-views.json'))
    assert len(media['views'])==8 and media['trajectory_sha256']==proof['trajectory_sha256']
    return dict(run=folder.name,stop=score['stop'],elapsed_s=score['sim_seconds'],order=order,hardware=score['hardware'],new_training=score['training_episodes'],
                sensor_replay=replay,observer=contacts(folder,case['source'],case['destination']),sensor_captures=vision['camera_captures'],
                controller_events=vision['events'],seen_part=vision['part_fixes'],source_hash=proof['code_sha256']['onboard_recovery.py'],
                trajectory=proof['trajectory_sha256'],scene_hash=canonical_scene(folder/'scene.xml'),view_receipt=folder.name+'-views.json',
                link=f"http://100.122.29.80:8770/history?run={folder.name}&camera=grip")

if __name__=='__main__':
    depth = '--depth' in sys.argv
    candidate_name = 'door-triangle-depth-bi' if depth else cfg['candidate']
    changes = {'onboard_recovery.py','onboard_top_empty.py'} if depth else {'onboard_recovery.py'}
    results=[]
    for case in cfg['cases']:
        original,candidate=[runner.run_folder(label,case) for label in [cfg['control'],candidate_name]]
        a,b=[load(f/'onboard-score.json') for f in (original,candidate)]
        assert a['initial_pose']==b['initial_pose'] and a['provenance']['policy_options']==b['provenance']['policy_options']
        aa,bb=(s['provenance']['code_sha256'] for s in (a,b))
        assert set(aa)==set(bb) and {k for k in aa if aa[k]!=bb[k]}==changes
        left,right=[audit_case(folder,case) for folder in [original,candidate]]
        assert left['scene_hash']==right['scene_hash']
        with np.load(original/'trajectory.npz') as x,np.load(candidate/'trajectory.npz') as y:
            n=min(len(x['time']),len(y['time']))
            assert np.array_equal(x['qpos'][0],y['qpos'][0]) and np.array_equal(x['qvel'][0],y['qvel'][0])
            diffs=np.max(np.abs(x['qpos'][:n]-y['qpos'][:n]),axis=1)
            different=np.flatnonzero(diffs>1e-7)
            earliest=None if not len(different) else float(x['time'][different[0]])
        results.append(dict(**case,first_physics_difference_s=earliest,control=left,candidate=right))
    (study/('depth-results.json' if depth else 'results.json')).write_text(json.dumps(results,indent=2)+'\n')
