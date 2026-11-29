"""Check both physical shipment pairs and their terminal views before writing a report."""
import json
from hashlib import sha256
from difflib import unified_diff
from pathlib import Path
from xml.etree import ElementTree
import sys

import mujoco
import numpy as np

study = Path(__file__).resolve().parent
shipment = study.parent / 'nov29-persistent-orders'
sys.path[:0] = [str(study.parent/'nov29-tag-layout'),str(study.parent/'nov29-no-part-tags'),str(study.parents[3])]
import verify_layout
import trial
from onboard_drop_audit import first_drop

def read(path):
    return json.loads(path.read_text())

def file_hash(path):
    with path.open('rb') as handle:
        digest = sha256()
        for block in iter(lambda:handle.read(1024*1024),b''):
            digest.update(block)
        return digest.hexdigest()

def model_signature(path, tree):
    xml = path.read_text()
    root = ElementTree.fromstring(xml)
    assets = {}
    meshdir = Path(root.find('compiler').get('meshdir'))
    for node in root.iter():
        if 'file' not in node.attrib: continue
        asset = Path(node.get('file'))
        if node.tag=='mesh' and not asset.is_absolute():
            asset = meshdir / asset
        assert asset.is_absolute()
        assets[str(asset.relative_to(tree))] = file_hash(asset)
    return dict(xml_sha256_with_tree_prefix_normalized=sha256(xml.replace(str(tree),'ROOT').encode()).hexdigest(),
                asset_count=len(assets),asset_hashes_sha256=sha256(json.dumps(assets,sort_keys=True).encode()).hexdigest())

plan = read(study/'protocol.json')
order = read(shipment/'protocol.json')
pairs = []
cameras = {'head','policy-head','wide','robot','source','destination','grip','eye'}
shelf = 'source_cell04_shelf'

def examine(label, seed, baseline):
    folder = trial.runs / f'{label}-{seed}-head-rgbd-shipment'
    score = read(folder/'onboard-score.json')
    assert score['kind']=='shipment' and score['seed']==seed and score['cohort']==label and score['profile']=='head-rgbd'
    provenance = score['provenance']
    assert provenance['audit_passed'] and provenance['physics_resets']==0 and provenance['vision']['gait']=='sonic-aisle'
    recipe = read(folder/'work-order.json')
    rows = score['by_order']
    assert score['requested']==len(rows)==15
    assert [(r['source'],r['destination']) for r in rows]==list(zip(order['source_order'],order['destinations']))
    assert score['attempted']==sum(r['attempted'] for r in rows) and score['completed_without_help']==sum(r['accepted'] and not r['operator_intervention'] for r in rows)
    assert score['operator_interventions']==sum(r['operator_intervention'] for r in rows) and score['drops']==sum(r['drop'] for r in rows)
    replay = read(folder/'sensor-replay.json')
    assert replay['passed'] and replay['max_command_delta']==0 and replay['robot_bus_sha256']==file_hash(folder/'robot-bus.npz')==provenance['robot_bus_sha256']
    assert replay['dark_camera_replay']['tag_fixes']==0 and replay['dark_camera_replay']['stop']=='head_localization_unavailable'
    pictures=read(folder/'sensors/exposures.json')
    assert all(frame['camera']=='head' and frame.get('depth_sha256') for frame in pictures)
    assert len(pictures)==replay['checked_exposures']
    source = shipment if baseline else study
    receipt = read(source/(folder.name+'-views.json'))
    assert set(receipt['views'])==cameras and receipt['trajectory_sha256']==file_hash(folder/'trajectory.npz')==provenance['trajectory_sha256']
    assert all(v['http']==206 and v['near_end_frame_decoded'] and abs(v['duration_s']-score['sim_seconds'])<.045 for v in receipt['views'].values())
    contacts = read(shipment/'second-contacts.json' if baseline and seed==plan['seeds'][0] else study/(folder.name+'-contacts.json'))
    assert contacts['run']==folder.name
    wrist = sum(c['frames'] for c in contacts['contacts'] if c['robot_link']=='right_wrist_yaw_link' and c['foreign_geom']==shelf)
    geom = verify_layout.physics_signature(folder/'scene.xml')
    tags = sorted(verify_layout.count(folder/'scene.xml'))
    assert len(tags)==94
    with np.load(folder/'trajectory.npz') as physical, np.load(folder/'robot-bus.npz') as bus:
        trace = {k:physical[k] for k in ('time','qpos','order_index','phase')}
        assert np.max(np.abs(trace['time']-bus['time']))<1e-5 and len(trace['time'])==replay['ticks']
        assert np.allclose(bus['head'][bus['head']>=0], [s['t'] for s in pictures],rtol=0,atol=0) and np.all(bus['wrist']<0)
        assert int(trace['order_index'][-1])+1==score['attempted'] and np.all(np.isin(np.diff(trace['order_index']),[0,1]))
        init = sha256(b''.join(physical[key][0].tobytes() for key in ('qpos','qvel','ctrl'))).hexdigest()
        index = trace['order_index']==1
        phases = {name:float(trace['time'][np.flatnonzero(index & (trace['phase']==name))[0]]) for name in dict.fromkeys(trace['phase'][index])}
        assert contacts['frames']==len(np.flatnonzero(index & (trace['phase']=='enter'))[::5])
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    for i,r in enumerate(rows[:score['attempted']]):
        r['scorer_confirmed_drop']=first_drop(model,trace,i,r['source'])
        if r['scorer_confirmed_drop']: assert r['drop']
        if r['accepted']: assert r['physically_released'] and r['in_assigned_pocket'] and r['rest_speed_m_s']<.025
    assert sum(score['training_episodes'].values())==0
    assert '5090' in score['hardware']['physics_device'] and '14900K' in score['hardware']['inference_device']
    details=dict(run=folder.name, attempted=score['attempted'],placed=score['completed_without_help'], drops=score['drops'],
                 help=score['operator_interventions'],elapsed_s=score['sim_seconds'],stop=score['stop'],rows=rows, entry=contacts,
                 wrist_yaw_to_overhead_frames=wrist, second_phases=phases,has_exited_second_source_entry='reach' in phases,
                 replay_ticks=replay['ticks'], head_frames=len(pictures), real_time_factor=score['real_time_factor'],
                 hardware=score['hardware'],training_episodes=score['training_episodes'],views=receipt['views'])
    tree=trial.deployments/('onboard-frozen-'+label)
    paired_identity=dict(geometry=geom,tag_ids=tags,scene=model_signature(folder/'scene.xml',tree),robot_calibration=model_signature(folder/'robot-calibration.xml',tree),
                         first_physics_state_sha256=init,initial_robot=score['initial_pose'],initial_parts=[r['initial_pose'] for r in rows],
                         opts=provenance['policy_options'], recipe_orders=recipe['orders'])
    return details,paired_identity,provenance['code_sha256']

base_folder = trial.original / 'sim_kitting/fullstack'
variant_folder = trial.deployments / ('onboard-frozen-'+plan['candidate']) / 'sim_kitting/fullstack'
old_physics = (base_folder/'physics.py').read_text()
new_physics = (variant_folder/'physics.py').read_text()
height_override = ("        approach_height = .048\n"
                   "        if self.part_type == 'upper_hatch_finisher' and self.source_slot >= 5:\n"
                   "            approach_height = .015\n")
assert new_physics.count(height_override)==1
restored = new_physics.replace(height_override,'')
for advance in ('-.215','-.215+travel'):
    changed=f'self.pick+[{advance},0,approach_height]'
    assert restored.count(changed)==1
    restored=restored.replace(changed,f'self.pick+[{advance},0,.048]')
assert restored == old_physics
(study/'approach.diff').write_text(''.join(unified_diff(old_physics.splitlines(True),new_physics.splitlines(True),'stock/physics.py','candidate/physics.py')))

for seed in plan['seeds']:
    before,a,old = examine(plan['baseline'],seed,True)
    after,b,new = examine(plan['candidate'],seed,False)
    assert a==b and set(old)==set(new)
    assert {k for k in old if old[k]!=new[k]}=={'physics.py'}
    original_path=trial.runs/before['run']
    changed_path=trial.runs/after['run']
    with np.load(original_path/'robot-bus.npz') as ab, np.load(changed_path/'robot-bus.npz') as cb:
        overlaps=min(len(ab['time']), len(cb['time']))
        posdiff=np.any(ab['position'][:overlaps]!=cb['position'][:overlaps],axis=1)
        firstpos=np.flatnonzero(posdiff)
        cmddiff=np.any(ab['command'][:overlaps]!=cb['command'][:overlaps],axis=1)
        firstcmd=np.flatnonzero(cmddiff)
        fresh_diff=dict(first_encoder_time_s=float(ab['time'][firstpos[0]]) if len(firstpos) else None,
                        first_motor_time_s=float(ab['time'][firstcmd[0]]) if len(firstcmd) else None)
    counter=read(study/f'matched-input-{seed}.json')
    assert counter['run']==before['run']
    if counter['first_difference']:
        assert counter['first_difference']['source']==9 and counter['first_difference']['phase_before'] in ('reach_pre','enter')
    pairs.append(dict(seed=seed,control=before,lowered=after,identical_scene_and_initial_state=a,
                      changed_code={'physics.py':[old['physics.py'],new['physics.py']]},
                      first_fresh_trajectory_difference=fresh_diff, matched_inputs=counter))
(study/'results.json').write_text(json.dumps({'pairs':pairs},indent=2)+'\n')

def watch(row,camera):
    return f"http://100.122.29.80:8770/history?run={row['run']}&camera={camera}"

def sampled(row):
    total=row['entry']['frames']
    if total==0:return 'Did not enter'
    count=row['entry']['wrist_to_overhead_shelf_by_dominant_normal_axis'].get('front/back',0)
    return f'{count}/{total} ({100*count/total:.1f}%)'

lines=['# A lower wrist approach to the hatch trim','',
       'S09 sits below another shelf. During the first original shipment, the right wrist repeatedly met the upright front edge of that shelf. We lowered the open-hand approach from 48 mm to 15 mm above the estimated pickup point and ran the two predeclared 15-part shipments. The final grasp height, rack, gait and sensors were identical.','',
       '| Start | Approach | Parts attempted / 15 | Placed unaided | Drops | Help | Simulated time | Right wrist touching the front shelf edge during S09 entry | Playback |',
       '|---|---|---:|---:|---:|---:|---:|---|---|']
for pair in pairs:
    for arm,label in [('control','48 mm'),('lowered','15 mm')]:
        row=pair[arm]
        lines.append(f"| {pair['seed']} | {label} | {row['attempted']}/15 | {row['placed']} | {row['drops']} | {row['help']} | {row['elapsed_s']:.2f} s | {sampled(row)} | [Head]({watch(row,'policy-head')}) · [Right hand]({watch(row,'grip')}) |")
lines+=['','The contact column counts any right-wrist link touching the upright face of the shelf above S09 on every fifth motor tick during entry. An order that stops before S09 cannot measure that clearance.','','## Order outcomes','']
for pair in pairs:
    for arm,label in [('control','48 mm'),('lowered','15 mm')]:
        row=pair[arm]
        outcomes=[f"S{x['source']:02d} → D{x['destination']:02d} {x['stop'].replace('_',' ')} ({x['cycle_seconds']:.2f} s)" for x in row['rows'] if x['attempted']]
        lines.append(f"- Start {pair['seed']}, {label}. "+'. '.join(outcomes)+f". {15-row['attempted']} parts did not run.")
        if row['rows'][0]['accepted']:
            first=row['rows'][0]
            lines.append(f"  At shutdown, the first B-pillar was released in D08, {first['position_error_mm']:.1f} mm from the specified pose and moving at {first['rest_speed_m_s']:.3f} m/s.")
        if row['entry']['frames']:
            middle=sum(c['frames'] for c in row['entry']['contacts'] if c['foreign_geom']=='source_cell09_shelf' and c['robot_link']=='right_hand_middle_1_link')
            index=sum(c['frames'] for c in row['entry']['contacts'] if c['foreign_geom']=='source_cell09_shelf' and c['robot_link']=='right_hand_index_1_link')
            lines.append(f"  Against the shelf supporting the S09 part, the right middle finger contacted {middle}/{row['entry']['frames']} samples and the index finger contacted {index}/{row['entry']['frames']}.")
            normals=row['entry']['wrist_to_overhead_shelf_by_dominant_normal_axis']
            lines.append(f"  The wrist touched the upright shelf face in {normals.get('front/back',0)}/{row['entry']['frames']} entry samples, a horizontal shelf face in {normals.get('top/underside',0)} and a side face in {normals.get('side',0)}.")
    r=pair['matched_inputs']; d=r['first_difference']
    if d:
        lines.append(f"- On the same original head images and encoder/IMU history for this start, both approaches issued {r['identical_prefix_ticks']:,} identical motor commands. The first difference was at {d['seconds']:.2f} s on S{d['source']:02d} during {d['phase_before'].replace('_',' ')}.")
    else:
        lines.append(f"- Both approaches issued identical motor commands on all {r['identical_prefix_ticks']:,} original input updates for this start.")
    fresh=pair['first_fresh_trajectory_difference']
    t=fresh['first_motor_time_s']
    if t is not None:
        lines.append(f"- In independent physics runs with this same start, the first motor outputs differed at {t:.2f} s. The matched-input check above isolates the software change.")
lines += ['','On the start that exposed the obstruction, the lower approach gave the wrist more clearance at the front edge, but brought the fingers into contact with the shelf supporting the part. The robot still could not advance to the grasp. This test holds rack height and guides fixed.','','## Evidence','']
for arm,label in [('control','48 mm'),('lowered','15 mm')]:
    rows=[p[arm] for p in pairs]
    attempted=sum(r['attempted'] for r in rows)
    done=sum(r['placed'] for r in rows)
    drops=sum(r['drops'] for r in rows)
    helps=sum(r['help'] for r in rows)
    lines.append(f"- {label}: {sum(r['placed']==15 for r in rows)}/2 shipments finished, {done}/{attempted} attempted parts placed unaided, {drops}/{attempted} dropped and {helps}/{attempted} required help.")
all_runs=[p[arm] for p in pairs for arm in ('control','lowered')]
lines+=['',f"The G1 used head color and depth, joint encoders and IMU. The scorer independently checked physical contacts and final seating. Across the four shipments, replay reproduced {sum(r['replay_ticks'] for r in all_runs):,} updates from {sum(r['head_frames'] for r in all_runs):,} head exposures. All 32 films decoded through the end. The RTX 5090 simulated physics and cameras. The i9-14900K ran inference. No new training episodes were used.",
        '', '[Predeclared change](protocol.json) · [Exact waypoint change](approach.diff) · [Per-order state, contacts, timestamps and all camera receipts](results.json)']
(study/'README.md').write_text('\n'.join(lines)+'\n')
