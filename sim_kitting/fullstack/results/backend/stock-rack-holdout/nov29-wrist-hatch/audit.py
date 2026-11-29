"""Audit matched physics scores and measure specifically the candidate's wrist-dependent motor effects."""
import collections,hashlib,importlib.util,json,sys,time
from pathlib import Path
from unittest.mock import patch
import numpy as np
import mujoco
from sim_kitting.fullstack.onboard_replay import camera_frame, MotorSample, register_nissan_parts

study=Path(__file__).resolve().parent;p=json.loads((study/'protocol.json').read_text())
base=Path.home()/'.local/share/reel-to-real';runs=base/'latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
def load_module(name,path):
 s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
old=load_module('wrist_bus_replay',study.parent/'nov29-wrist94/mask_wrist.py')
layout=load_module('tag_layout',study.parent/'nov29-tag-layout/verify_layout.py')
read=lambda path:json.loads(path.read_text())

def action_test(folder,reference_kind):
    # Both policies see the same head, wrist, encoder and IMU measurements. Only the candidate's hatch-specific fallback is switched off for the second policy.
    recipe=read(folder/'work-order.json');m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'));register_nissan_parts();assert m.nq==7+m.nu
    active=old.sensor_policy(m,recipe)
    with patch('sim_kitting.fullstack.onboard_wrist_hatch.make_wrist_pinch',lambda base_type:base_type):
        unchanged=old.sensor_policy(m,recipe)
    bus=np.load(folder/'robot-bus.npz',allow_pickle=False);d=folder/'sensors';rows={(r['camera'],r['t']):r for r in read(d/'exposures.json')};count=collections.Counter();phases=collections.Counter();first=None;first_per_phase={}
    for i,t in enumerate(bus['time']):
        frames={k:camera_frame(d,rows[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0};count.update(frames.keys());assert all(f.depth is not None for f in frames.values())
        packet=MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
        a=active.update(packet,frames);b=unchanged.update(packet,frames)
        expected,phase_now=(a,active.phase) if reference_kind=='candidate' else (b,unchanged.phase)
        assert np.max(np.abs(expected-bus['command'][i]))<1e-7 and phase_now==bus['phase'][i]
        dev=float(np.max(np.abs(a-b)));arm=np.argmax(np.abs(a-b));phase=str(bus['phase'][i])
        if dev>1e-7:
            phases[phase]+=1; event={'time_s':float(t),'joint':m.actuator(int(arm)).name,'delta_rad':dev,'phase':phase};first_per_phase.setdefault(phase,event)
            if first is None:first=event
    return dict(verified_motor_ticks=len(bus['time']),checked_rgbd=dict(count),first_change=first,changed_motor_ticks_by_phase=dict(phases),first_change_by_phase=first_per_phase)

def contacts(folder):
    # Offline scoring only. Rebuild contacts at actual saved 50 Hz states, with no world state passed to either controller.
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m);trace=np.load(folder/'trajectory.npz',allow_pickle=False);obj=m.body('part_03').id
    body_names=[m.body(int(b)).name for b in m.geom_bodyid];geom_names=[m.geom(i).name for i in range(m.ngeom)];periods=collections.defaultdict(list);phase_slots=collections.defaultdict(collections.Counter)
    def record(label,t,i):
        slot=periods[label]
        if slot and slot[-1][2]==i-1:slot[-1][1:]=[t,i]
        else:slot.append([t,t,i])
    for i,(t,q,phase) in enumerate(zip(trace['time'],trace['qpos'],trace['phase'])):
        d.qpos[:]=q;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d);touch=set()
        for c in d.contact[:d.ncon]:
            if c.dist>0:continue
            a,b=map(int,c.geom)
            if m.geom_bodyid[b]==obj:a,b=b,a
            if m.geom_bodyid[a]!=obj:continue
            other=body_names[b];geom=geom_names[b]
            if other.startswith('right_hand_'):touch.add(other.split('_')[2]);touch.add('right_hand')
            if other in ('target_cart','source_cart'):touch.add(other);touch.add(geom)
            if geom=='floor':touch.add('floor')
        if 'thumb' in touch and ('index' in touch or 'middle' in touch):touch.add('opposed_fingers')
        for k in touch:record(k,round(float(t),3),i)
        phase_slots[str(phase)].update(touch)
    return dict(intervals={k:[a[:2] for a in v] for k,v in periods.items()},phase_contact_sample_counts={k:dict(v) for k,v in phase_slots.items()})

def summarize(folder,key):
    score=read(folder/'onboard-score.json');v=score['provenance']['vision'];replay=read(folder/'sensor-replay.json');assert replay['passed'] and replay['max_command_delta']==0 and score['provenance']['audit_passed'];assert score['profile']==p['profile'] and v['gait']=='sonic-aisle'
    n=collections.Counter(note[1] for note in v['source_centered_faces']);n.update(note[1] for note in v['source_withdrawal'])
    init=hashlib.sha256(json.dumps(score['initial_pose'],sort_keys=True).encode()).hexdigest();contact=contacts(folder)
    ids=layout.count(folder/'scene.xml');assert len(ids)==94 and not layout.missing_ids()&ids
    row=dict(run=folder.name,seed=score['seed'],condition=key,profile=score['profile'],init_pose_sha256=init,physics=layout.physics_signature(folder/'scene.xml'),
             scores=score['by_order'][0],completed=score['completed_without_help'],stop=score['stop'],drops=score['drops'],interventions=score['operator_interventions'],
             sim_seconds=score['sim_seconds'],hardware=score['hardware'],training=score['training_episodes'],sensors=v['camera_captures'],
             readings=dict(n),generic_part_fixes=v['part_fixes'],matched_replay=replay,source_receipt=v['source_centered_faces'],withdrawal_receipt=v['source_withdrawal'],motions=v['events'],scorer_contacts=contact)
    row['wrist_fallback_replay']=action_test(folder,key)
    return row

for seed in p['seeds']:
 group=[]
 for key in ('control','candidate'):
    name=f"{p[key]}-{seed}-{p['profile']}-s03";folder=runs/name
    while not (folder/'sensor-replay.json').exists():time.sleep(2)
    group.append(summarize(folder,key))
 assert group[0]['init_pose_sha256']==group[1]['init_pose_sha256'] and group[0]['physics']==group[1]['physics']
 (study/f'S03-{seed}.json').write_text(json.dumps(group,indent=2)+'\n')
 print(seed,[(r['stop'],r['sim_seconds'],r['readings']) for r in group],flush=True)
