"""Score the level-palm experiment against the two already verified original shipments."""
from collections import Counter
from difflib import unified_diff
from hashlib import sha256
from pathlib import Path
import json
import sys

import mujoco
import numpy as np

experiment=Path(__file__).resolve().parent
closure_test=sys.argv[1:]==['closure']
study=experiment/'closure' if closure_test else experiment
sys.path[:0]=[str(experiment.parent/'nov29-no-part-tags'),str(experiment.parent/'nov29-tag-layout'),str(experiment.parents[3])]
import trial
from onboard_drop_audit import first_drop
from verify_layout import count, physics_signature


def read(path):
    return json.loads(path.read_text())


def hash_file(path):
    with path.open('rb') as stream:
        h=sha256()
        for block in iter(lambda:stream.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def asset_signature(folder, tree):
    from xml.etree import ElementTree as ET
    xml=(folder/'scene.xml').read_text()
    desired=sha256(xml.replace(str(tree),'ROOT').encode()).hexdigest()
    m=ET.fromstring(xml)
    meshdir=Path(m.find('compiler').get('meshdir'))
    assets={}
    for node in m.iter():
        if 'file' in node.attrib:
            path=Path(node.get('file'))
            if not path.is_absolute():path=meshdir/path
            assets[str(path.relative_to(tree))]=hash_file(path)
    return desired,sha256(json.dumps(assets,sort_keys=True).encode()).hexdigest()


def summary(scores):
    rows=[r for x in scores for r in x['rows'] if r['attempted']]
    return dict(shipments_finished=sum(x['placed']==15 for x in scores),attempted=len(rows),
                requested=15*len(scores),placed=sum(r['accepted'] and not r['operator_intervention'] for r in rows),
                dropped=sum(r['drop'] for r in rows),help=sum(r['operator_intervention'] for r in rows))


def contact_line(contacts):
    def finger(which):
        return sum(x['frames'] for x in contacts['contacts'] if x['robot_link']==f'right_hand_{which}_1_link' and x['foreign_geom']=='source_cell09_shelf')
    front=contacts['wrist_to_overhead_shelf_by_dominant_normal_axis'].get('front/back',0)
    n=contacts['frames']
    return f"{front}/{n} wrist to upper front edge, {finger('index')}/{n} index and {finger('middle')}/{n} middle finger to supporting shelf" if n else 'S09 entry was never reached'


def watch(row,view):
    return f"http://100.122.29.80:8770/history?run={row['run']}&camera={view}"


plan=read(study/'protocol.json')
prior=read(experiment.parent/'nov29-hatch-approach/results.json')['pairs']
level_study=read(experiment/'results.json')['pairs'] if closure_test else []
reference_tree=trial.deployments/('onboard-frozen-'+plan['baseline'])
tree=trial.deployments/('onboard-frozen-'+plan['candidate'])
candidate_module=tree/'sim_kitting/fullstack/physics.py'
original_module=reference_tree/'sim_kitting/fullstack/physics.py'
stock=original_module.read_text(); expected=stock
for old,new in read(study/'waypoint.json')['replacements']:
    assert expected.count(old)==1
    expected=expected.replace(old,new)
assert expected==candidate_module.read_text()
(study/'approach.diff').write_text(''.join(unified_diff(stock.splitlines(True),expected.splitlines(True),'stock/physics.py','level/physics.py')))

pairs=[]
for seed in plan['seeds']:
    predecessor=next(p for p in prior if p['seed']==seed)
    level_reference=next((p['level'] for p in level_study if p['seed']==seed),None)
    original=level_reference if closure_test else predecessor['control']
    original_folder=trial.runs/original['run']
    ground=read(original_folder/'onboard-score.json')
    run=plan['candidate']+f'-{seed}-head-rgbd-shipment'
    folder=trial.runs/run
    score=read(folder/'onboard-score.json')
    s=score['provenance']; o=ground['provenance']
    assert s['audit_passed'] and s['physics_resets']==0 and s['policy_options']==o['policy_options']
    assert set(s['code_sha256'])==set(o['code_sha256'])
    assert [k for k,v in o['code_sha256'].items() if s['code_sha256'][k]!=v]==['physics.py']
    assert s['code_sha256']['physics.py']==hash_file(candidate_module) and o['code_sha256']['physics.py']==hash_file(original_module)
    assert score['initial_pose']==ground['initial_pose'] and score['profile']==ground['profile']=='head-rgbd'
    assert score['cohort']==plan['candidate'] and score['seed']==seed and score['kind']=='shipment' and score['requested']==15
    assert s['vision']['gait']=='sonic-aisle'
    ident=predecessor['identical_scene_and_initial_state']
    geometry=physics_signature(folder/'scene.xml')
    assert geometry==ident['geometry'] and sorted(count(folder/'scene.xml'))==ident['tag_ids'] and len(ident['tag_ids'])==94
    assert asset_signature(folder,tree)==(ident['scene']['xml_sha256_with_tree_prefix_normalized'],ident['scene']['asset_hashes_sha256'])
    assert (folder/'robot-calibration.xml').read_text().replace(str(tree),'ROOT')==(original_folder/'robot-calibration.xml').read_text().replace(str(reference_tree),'ROOT')
    assert read(folder/'work-order.json')['orders']==read(original_folder/'work-order.json')['orders']
    rows=score['by_order'];assert len(rows)==15
    assert [(r['source'],r['destination'],r['family'],r['initial_pose']) for r in rows]==[(r['source'],r['destination'],r['family'],r['initial_pose']) for r in ground['by_order']]
    pictures=read(folder/'sensors/exposures.json'); replay=read(folder/'sensor-replay.json')
    assert replay['passed'] and replay['max_command_delta']==0 and replay['checked_exposures']==len(pictures)
    assert replay['robot_bus_sha256']==s['robot_bus_sha256']==hash_file(folder/'robot-bus.npz')
    assert all(x['camera']=='head' and x['depth_sha256'] for x in pictures)
    rec=read(study/(run+'-views.json'))
    assert rec['trajectory_sha256']==s['trajectory_sha256']==hash_file(folder/'trajectory.npz')
    assert set(rec['views'])==set(original['views']) and len(rec['views'])==8
    assert all(v['near_end_frame_decoded'] and v['http']==206 and abs(v['duration_s']-score['sim_seconds'])<.045 for v in rec['views'].values())
    with np.load(folder/'trajectory.npz') as traj, np.load(folder/'robot-bus.npz') as bus, np.load(original_folder/'robot-bus.npz') as old_bus:
        trace={k:traj[k] for k in ('qpos','phase','time','order_index')}
        init=sha256(b''.join(traj[k][0].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest()
        assert init==ident['first_physics_state_sha256']
        assert np.all(np.isin(np.diff(trace['order_index']),[0,1])) and trace['order_index'][-1]+1==score['attempted']
        assert len(trace['time'])==replay['ticks'] and np.max(np.abs(trace['time']-bus['time']))<1e-5 and np.all(bus['wrist']<0)
        assert [x['t'] for x in pictures]==bus['head'][bus['head']>=0].tolist()
        common=min(len(bus['time']),len(old_bus['time']))
        changed=np.flatnonzero(np.any(bus['command'][:common]!=old_bus['command'][:common],axis=1))
        fresh_diff=float(bus['time'][changed[0]]) if len(changed) else None
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    for i,r in enumerate(rows[:score['attempted']]):
        if r['accepted']:assert r['physically_released'] and r['in_assigned_pocket'] and r['rest_speed_m_s']<.025
        drop=first_drop(model,trace,i,r['source'])
        if drop:assert r['drop']
        r['independent_drop_event']=drop
    contacts=read(study/(run+'-contacts.json'))
    assert contacts['frames']==len(np.flatnonzero((trace['order_index']==1)&(trace['phase']=='enter'))[::5])
    second=trace['order_index']==1
    phases={ph:float(trace['time'][np.flatnonzero(second & (trace['phase']==ph))[0]]) for ph in dict.fromkeys(trace['phase'][second])}
    counter=read(study/f'matched-input-{seed}.json')
    assert counter['first_difference']['source']==9 and counter['first_difference']['phase_before'] in (('reach','enter') if closure_test else ('reach_pre',))
    grip=read(study/f'physical-grasp-{seed}.json')
    c=dict(physical_grasp_by_phase=grip,run=run,elapsed_s=score['sim_seconds'],placed=score['completed_without_help'],attempted=score['attempted'],
           drops=score['drops'],help=score['operator_interventions'],stop=score['stop'],rows=rows,entry=contacts,
           second_phases=phases,hardware=score['hardware'],training_episodes=score['training_episodes'],real_time_factor=score['real_time_factor'],
           replay_ticks=replay['ticks'],head_frames=len(pictures),views=rec['views'])
    if closure_test:
        gate=read(study/f'gate-audit-{seed}.json')
        assert gate['run']==run and gate['summary']['exact_replay_ticks']==c['replay_ticks']
        c['sensor_gate']=gate['summary']
        c['pad_clearance']=read(study/f'pad-gaps-{seed}.json')
        c['static_thumb_workspace']=read(study/f'thumb-workspace-{seed}.json')['summary']
    assert not any(c['training_episodes'].values()) and '5090' in c['hardware']['physics_device'] and '14900K' in c['hardware']['inference_device']
    pairs.append(dict(seed=seed,control=original,level=c,only_changed_source='physics.py',identical_fixture_geometry=geometry,
                      initial_state_sha256=init,first_motor_change_same_input=counter,first_motor_change_fresh_sim_s=fresh_diff))
totals={arm:summary([p[arm] for p in pairs]) for arm in ('control','level')}
(study/'results.json').write_text(json.dumps({'totals':totals,'pairs':pairs},indent=2)+'\n')
labels=[('control','Level palm' if closure_test else 'Original'), ('level','Visual pinch' if closure_test else 'Level palm')]
lines=['# Entering the source rack with a level hand','','The G1 approaches the hatch trim with its palm level and its fingers partly folded. During the last reach, the hand reopens and turns to the grasp angle measured from the head camera. The pickup height, rack, contact surfaces and sensors are the same as in the original shipments.','',
       '| Start | Approach | Placed / attempted / ordered | Dropped | Needed help | Elapsed | Playback |','|---|---|---|---:|---:|---:|---|']
if closure_test:
    lines[0]='# Closing on the observed hatch pickup location'
    lines[2]='The G1 uses its last head-camera observation of the hatch and its encoded finger positions to bring the pads toward the pickup boss. It starts closing when the thumb and an opposing finger bracket the pickup area. The wrist holds its measured position and angle as the fingers close. If it cannot confirm that alignment, it requests help.'
for pair in pairs:
    for arm,label in labels:
        row=pair[arm]
        lines.append(f"| {pair['seed']} | {label} | {row['placed']} / {row['attempted']} / 15 | {row['drops']} | {row['help']} | {row['elapsed_s']:.2f} s | [Hand close-up]({watch(row,'grip')}) · [Head camera]({watch(row,'policy-head')}) |")
lines+=['','## What happened at the shelf','']
for p in pairs:
    for arm,label in labels:
        row=p[arm]
        orders='. '.join(f"S{r['source']:02d} → D{r['destination']:02d} {r['stop'].replace('_',' ')} ({r['cycle_seconds']:.2f} s)" for r in row['rows'] if r['attempted'])
        lines.append(f"- Start {p['seed']}, {label.lower()}. {orders}. The sampled contacts were {contact_line(row['entry'])}.")
    grip=p['level']['physical_grasp_by_phase']
    if 'close' in grip:
        reach=grip.get('reach')
        if reach:
            lines.append(f"- During the final reach, the thumb and an opposing finger touched the hatch at the same time on {reach['opposed_on_target']}/{reach['frames']} motor ticks. When the hand closed, opposing contact was present on {grip['close']['opposed_on_target']}/{grip['close']['frames']} ticks.")
    if closure_test:
        gate=p['level']['sensor_gate']
        n=gate['fresh_pose_ticks']
        lines.append(f"- The camera had seen the pickup feature within the previous second on {n}/{gate['final_reach_ticks']} final-reach ticks. On those {n} ticks, the thumb and opposing pad were on opposite sides within the allowed distances on {gate['fresh_and_opposite_sides']} ticks. Both pads overlapped the pickup window on {gate['fresh_and_pad_overlap']} ticks and their midpoint was inside the allowed region on {gate['fresh_and_centered']} ticks. All conditions held together on {gate['accepted_ticks']} ticks.")
        clearance=p['level']['pad_clearance']
        thumb=clearance['true_distance_thumb_pad_to_pickup_boss_mm']
        depth=clearance['apparent_alignment']['thumb_along_pickup_depth']
        lines.append(f"- On {depth['above_bound_ticks']}/{n} fresh observations, the thumb was outside the fore/aft pickup window. In the physics record, the smallest gap between the thumb pad and the grasp face was {thumb['min']:.1f} mm. The median gap was {thumb['median']:.1f} mm.")
    r=p['first_motor_change_same_input'];lines.append(f"- On the same recorded head images and motor/IMU inputs, the first {r['identical_prefix_ticks']:,} commands were identical. The first change was during S09 {r['first_difference']['phase_before'].replace('_',' ')} at {r['first_difference']['seconds']:.2f} s.")
lines+=['','## Experimental limits','',
        'The same two starts informed the posture choice. The offline clearance calculation moved the recorded hand envelope forward by 35 mm and compared the remaining space at the front of S09. It approximates arm geometry and does not account for balance or whether the motors can achieve the target. Only the full physical runs count toward the results above.',
        '',f"One head RGB-D camera, encoders and an IMU fed the unassisted controller. Offline sensor-only replays reproduced all {sum(p[a]['replay_ticks'] for p in pairs for a in ('control','level')):,} original commands. All 32 recorded views played through the final frames. Physics ran on the RTX 5090, inference on the i9-14900K. All four runs used zero new training episodes.",
        '', '[Study design](protocol.json) · [Offline envelope estimates](entry-envelope.json) · [All scores, contacts and playback receipts](results.json)']
if closure_test:
    lines[-5]='The same two starts informed the visual alignment rule. A part pose older than one second cannot start closure. Ground-truth contact was read only by the independent scorer after the run. Each 15-part order starts from its full original inventory.'
    lines[-1]='[Study design](protocol.json) · [Prior level-hand control](../README.md) · [Per-run scores and recordings](results.json)'
    evaluated=[p['level']['static_thumb_workspace'] for p in pairs]
    counts=' and '.join(f"{a['frames_reaching_contact_0_5mm']}/{a['frames_with_opposing_contact']}" for a in evaluated)
    lines[-1:-1]=['With the wrist held at its recorded pose and an opposing finger already touching the trim, an offline scan of the three thumb joints found positions that reached the pickup boss in '+counts+' snapshots. The scan varied each thumb joint up to 30 degrees. It omits collisions, contact forces and motor limits beyond the joint ranges. An actual pickup with independent thumb positioning still needs a physical trial.', '']
(study/'README.md').write_text('\n'.join(lines)+'\n')
