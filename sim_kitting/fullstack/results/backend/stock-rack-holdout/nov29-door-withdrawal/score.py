"""Independent post-run inspection of physical support, source geometry and full-rack KPIs."""
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import mujoco
import numpy as np
from sim_kitting.fullstack.compact_cell import MOUTH_X
from run import cfg,runner,study

def physical_clearance(model,data,body):
    # Use plant geometry only in this external scorer, after the controller step.
    selected=np.flatnonzero((model.geom_bodyid==body)&(model.geom_contype==2))
    edge=-float('inf')
    for g in selected:
        if model.geom_type[g]==mujoco.mjtGeom.mjGEOM_SPHERE:extent=model.geom_size[g][0]
        elif model.geom_type[g]==mujoco.mjtGeom.mjGEOM_BOX:extent=abs(data.geom_xmat[g].reshape(3,3)[0])@model.geom_size[g]
        else:raise ValueError(model.geom_type[g])
        edge=max(edge,data.geom_xpos[g,0]+extent)
    pair=data.contact.geom[:data.ncon]; hit=model.geom_bodyid[pair]==body
    real=hit.any(axis=1)&(data.contact.dist[:data.ncon]<=0.)
    adjacent=np.where(hit[real,0],pair[real,1],pair[real,0])
    contacts=sorted({model.geom(int(g)).name for g in adjacent})
    bones={model.body(int(model.geom_bodyid[g])).name for g in adjacent}
    fingers=sorted({n.split('_')[2] for n in bones if n.startswith('right_hand_')})
    return dict(rear_clearance_mm=round(float((MOUTH_X-edge)*1000),2),source_contacts=[n for n in contacts if n.startswith('source_')],
                fingers=fingers,opposed='thumb' in fingers and bool({'index','middle'}&set(fingers)),floor='floor' in contacts,
                palm_distance_mm=round(float(1000*np.linalg.norm(data.xpos[body]-data.site('grasp_center').xpos)),2))

def load(p):return json.loads(p.read_text())

def scan(folder,case):
    score=load(folder/'onboard-score.json'); replay=load(folder/'sensor-replay.json')
    receipt=study/(folder.name+'-views.json')
    if not receipt.exists():receipt=study.parent/'nov29-door-inspection'/receipt.name
    receipt_body=load(receipt)
    assert sorted(receipt_body['views'])==sorted(['wide','robot','source','destination','eye','head','grip','policy-head'])
    assert all(v['near_end_frame_decoded'] for v in receipt_body['views'].values())
    assert receipt_body['trajectory_sha256']==score['provenance']['trajectory_sha256']
    assert replay['passed'] and replay['max_command_delta']==0 and replay['robot_bus_sha256']==hashlib.sha256((folder/'robot-bus.npz').read_bytes()).hexdigest()
    assert score['provenance']['audit_passed'] and not score['provenance']['physics_resets']
    vision=score['provenance']['vision'];assert set(vision['camera_captures'])=={'head'}
    events=vision['events']
    score_order=score['by_order'][0]
    assert (score_order['source'],score_order['destination'],score['seed'])==(case['source'],case['destination'],case['seed'])
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
    b=m.body(f"part_{case['source']:02d}").id;byphase={}; floor_t=None
    with np.load(folder/'trajectory.npz') as f:
        q0=hashlib.sha256(f['qpos'][0].tobytes()+f['qvel'][0].tobytes()).hexdigest()
        for i,(q,phase,t) in enumerate(zip(f['qpos'],f['phase'],f['time'])):
            d.qpos[:]=q;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
            state=physical_clearance(m,d,b)
            phase=str(phase);mmt=dict(t=round(float(t),3),**state)
            box=byphase.setdefault(phase,dict(first=mmt,samples=0,opposed=0,source_contact=0,floor=0))
            box['last']=mmt;box['samples']+=1;box['opposed']+=int(state['opposed']);box['source_contact']+=int(bool(state['source_contacts']));box['floor']+=int(state['floor'])
            if state['floor'] and floor_t is None: floor_t=float(t)
    return dict(run=folder.name,initial_qpos_qvel_sha=q0,first_carry=byphase.get('carry',{}).get('first'),
                time_s=score['sim_seconds'],halt=score['stop'],score=score_order,first_floor_s=floor_t,
                outcome_by_phase=byphase,events=events,replay=replay,views=receipt_body['views'],
                gpu=score['hardware'],training=score['training_episodes'],camera=vision['camera_captures'],
                code_hashes=score['provenance']['code_sha256'],trajectory_sha=score['provenance']['trajectory_sha256'])
if __name__=='__main__':
    rows=[]
    for case in cfg['cases']:
        triplet={k:scan(runner.run_folder(cfg[k],case),case) for k in ('control','candidate','reference')}
        a,b=triplet['control'],triplet['candidate']
        assert a['initial_qpos_qvel_sha']==b['initial_qpos_qvel_sha']==triplet['reference']['initial_qpos_qvel_sha']
        assert {n for n in a['code_hashes'] if a['code_hashes'][n]!=b['code_hashes'][n]}=={'onboard_recovery.py','onboard_top_empty.py'}
        rows.append(dict(**case,**triplet))
    (study/'results.json').write_text(json.dumps(rows,indent=2)+'\n')
