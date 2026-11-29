"""Verify the fresh shipments against the earlier visual-closure control."""
import json
import sys
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree

import mujoco
import numpy as np

study = Path(__file__).resolve().parent
stock = study.parents[1]
sys.path[:0] = [str(stock/'nov29-no-part-tags'), str(stock/'nov29-tag-layout'), str(stock.parents[2])]
import trial
from verify_layout import count, physics_signature
from onboard_drop_audit import first_drop


def load(path):
    return json.loads(path.read_text())


def digest(path):
    with path.open('rb') as stream:
        return sha256(stream.read()).hexdigest()


def assets(folder, root):
    scene = (folder/'scene.xml').read_text()
    tree = ElementTree.fromstring(scene)
    mesh = Path(tree.find('compiler').get('meshdir'))
    result = {}
    for node in tree.iter():
        if 'file' in node.attrib:
            path = Path(node.get('file'))
            if not path.is_absolute():
                path = mesh/path
            result[str(path.relative_to(root))] = digest(path)
    return scene.replace(str(root),'ROOT'),result


def link(run, camera):
    return 'http://100.122.29.80:8770/history?run='+run+'&camera='+camera


plan = load(study/'protocol.json')
baseline_tree = trial.deployments/('onboard-frozen-'+plan['baseline'])
candidate_tree = trial.deployments/('onboard-frozen-'+plan['candidate'])
old = (baseline_tree/'sim_kitting/fullstack/physics.py').read_text()
new = (candidate_tree/'sim_kitting/fullstack/physics.py').read_text()
expected = old
for needle, replacement in load(study/'waypoint.json')['replacements']:
    assert expected.count(needle) == 1
    expected = expected.replace(needle,replacement)
assert expected == new
histories = load(study.parent/'closure/results.json')['pairs']
prior = {x['seed']:x for x in histories}
pairs=[]
summary = ['# Can the G1 position its thumb for the hatch pickup?','',
           'The G1 uses its head camera to find the hatch and joint encoders to locate its fingertips. During the final reach it bends the three thumb joints independently. The rack, the wrist approach and the conditions for closing the hand match the preceding test.','',
           '| Shipment start | Approach | Placed / attempted / ordered | Drops | Needed help | Time to stop | View |',
           '|---|---|---:|---:|---:|---:|---|']
details=[]
for seed in plan['seeds']:
    reference = prior[seed]['level']
    base_folder = trial.runs/reference['run']
    folder = trial.runs/f"{plan['candidate']}-{seed}-head-rgbd-shipment"
    base_score = load(base_folder/'onboard-score.json')
    score = load(folder/'onboard-score.json')
    pre = load(study/f'first-thumb-{seed}.json')
    first = pre['first_difference']
    assert first['changed_actuators']==[f'right_hand_thumb_{i}_joint' for i in range(3)]
    assert first['max_abs_delta']['kp']==0 and first['max_abs_delta']['kd']==0
    assert pre['run']==reference['run'] and pre['first_difference']['source']==9 and pre['first_difference']['phase_before']=='reach'
    bp,cp=base_score['provenance'],score['provenance']
    assert cp['audit_passed'] and cp['physics_resets']==0 and cp['policy_options']==bp['policy_options']
    assert cp['code_sha256'].keys()==bp['code_sha256'].keys()
    assert {k for k,h in cp['code_sha256'].items() if h!=bp['code_sha256'][k]}=={'physics.py'}
    assert cp['code_sha256']['physics.py']==sha256(new.encode()).hexdigest()
    assert score['seed']==seed and score['requested']==15 and score['profile']=='head-rgbd' and score['kind']=='shipment'
    assert cp['vision']['gait']=='sonic-aisle' and score['initial_pose']==base_score['initial_pose']
    assert load(folder/'work-order.json')['orders']==load(base_folder/'work-order.json')['orders']
    rows=score['by_order']
    assert [r['initial_pose'] for r in rows]==[r['initial_pose'] for r in base_score['by_order']] and len(rows)==15
    assert assets(folder,candidate_tree)==assets(base_folder,baseline_tree)
    assert physics_signature(folder/'scene.xml')==prior[seed]['identical_fixture_geometry']
    assert sorted(count(folder/'scene.xml'))==sorted(count(base_folder/'scene.xml')) and len(count(folder/'scene.xml'))==94
    assert (folder/'robot-calibration.xml').read_text().replace(str(candidate_tree),'ROOT')==(base_folder/'robot-calibration.xml').read_text().replace(str(baseline_tree),'ROOT')
    views=load(study/(folder.name+'-views.json'))
    assert views['trajectory_sha256']==cp['trajectory_sha256']==digest(folder/'trajectory.npz')
    assert set(views['views'])==set(reference['views']) and len(views['views'])==8
    assert all(v['http']==206 and v['near_end_frame_decoded'] and abs(v['duration_s']-score['sim_seconds'])<.045 for v in views['views'].values())
    tape=load(folder/'sensor-replay.json')
    assert tape['passed'] and tape['max_command_delta']==0 and tape['robot_bus_sha256']==cp['robot_bus_sha256']==digest(folder/'robot-bus.npz')
    pictures=load(folder/'sensors/exposures.json')
    assert len(pictures)==tape['checked_exposures'] and all(p['camera']=='head' and p['depth_sha256'] for p in pictures)
    assert tape['dark_camera_replay']['stop']=='head_localization_unavailable'
    with np.load(folder/'trajectory.npz') as t,np.load(folder/'robot-bus.npz') as b,np.load(base_folder/'robot-bus.npz') as bb:
        trace={k:t[k] for k in ('phase','time','order_index','qpos')}
        init=sha256(b''.join(t[k][0].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest()
        assert init==prior[seed]['initial_state_sha256'] and len(t['time'])==tape['ticks']
        assert np.all(b['wrist']<0) and np.all(np.isin(np.diff(t['order_index']),[0,1]))
        assert t['order_index'][-1]+1==score['attempted'] and np.allclose(t['time'],b['time'],rtol=0,atol=1e-5)
        assert [p['t'] for p in pictures]==b['head'][b['head']>=0].tolist()
        common=min(len(b['time']),len(bb['time']))
        differences=np.flatnonzero(np.any(b['command'][:common]!=bb['command'][:common],axis=1))
        first_fresh=float(b['time'][differences[0]]) if len(differences) else None
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    for ix,row in enumerate(rows[:score['attempted']]):
        if row['accepted']:
            assert row['physically_released'] and row['in_assigned_pocket'] and row['rest_speed_m_s']<.025
        drop=first_drop(model,trace,ix,row['source'])
        if drop:
            assert row['drop']
        row['independent_drop_event']=drop
    contacts=load(study/f'physical-grasp-{seed}.json')
    rack=load(study/(folder.name+'-contacts.json'))
    gate=load(study/f'gate-audit-{seed}.json')
    assert gate['summary']['exact_replay_ticks']==tape['ticks']
    gap=load(study/f'pad-gaps-{seed}.json') if 'reach' in contacts else None
    hardware=score['hardware']
    assert '5090' in hardware['physics_device'] and '14900K' in hardware['inference_device']
    assert not any(score['training_episodes'].values())
    motion=load(study/f"{plan['candidate']}-{seed}-thumb-motion.json")
    assert motion['run']==folder.name
    applied=load(study/f'target-motion-{seed}.json')
    assert applied['run']==folder.name
    newrow=dict(measured_thumb_motion=motion['phases'],target_motion=applied,run=folder.name,elapsed_s=score['sim_seconds'],placed=score['completed_without_help'],
                attempted=score['attempted'],drops=score['drops'],help=score['operator_interventions'],
                stop=score['stop'],rows=rows,physical_grasp_by_phase=contacts,pad_clearance=gap,
                gate=gate['summary'],source_edge_contact=rack,hardware=hardware,training_episodes=score['training_episodes'],
                replay=tape,views=views['views'],replay_ticks=tape['ticks'],real_time_factor=score['real_time_factor'])
    pairs.append(dict(seed=seed,control=reference,independent_thumb=newrow,
                      first_difference_same_sensors=pre, first_difference_fresh_motor_time_s=first_fresh,initial_state_sha256=init))
    for label,arm in (('Previous grasp',reference),('Independent thumb',newrow)):
        summary.append(f"| {seed} | {label} | {arm['placed']} / {arm['attempted']} / 15 | {arm['drops']} | {arm['help']} | {arm['elapsed_s']:.2f} s | [Hand]({link(arm['run'],'grip')}) · [Head]({link(arm['run'],'policy-head')}) |")
    attempted='; '.join(f"S{r['source']:02d} → D{r['destination']:02d} {r['stop'].replace('_',' ')} in {r['cycle_seconds']:.2f} s" for r in rows if r['attempted'])
    details.append(f"- Start {seed}. {attempted}.")
    for phase in ('enter','reach','close','lift','extract'):
        if phase in contacts:
            c=contacts[phase]
            details.append(f"  - During {phase}, the thumb touched the hatch on {c['thumb_on_target']}/{c['frames']} motor ticks. The thumb and an opposing digit both touched it on {c['opposed_on_target']} ticks.")
    if gap:
        g=gap['true_distance_thumb_pad_to_pickup_boss_mm']
        oldgap=reference['pad_clearance']['true_distance_thumb_pad_to_pickup_boss_mm']
        details.append(f"  - Minimum thumb-pad gap to the hatch pickup face during the last reach was {g['min']:.1f} mm (previously {oldgap['min']:.1f} mm). Median gap was {g['median']:.1f} mm (previously {oldgap['median']:.1f} mm).")
    for event in applied['on_acceptance']:
        details.append(f"  - At the command to close, the head observation was {event['observed_age_s']:.2f} s old. Over that interval, the free part had shifted {event['part_motion_since_last_observation_mm']:.1f} mm and rotated {event['part_rotation_since_last_observation_deg']:.1f}°. The physical thumb pad was {event['true_thumb_gap_mm']:.1f} mm from the pickup face.")
    details.append(f"  - On identical recorded head, encoder and IMU input, the first {pre['identical_prefix_ticks']:,} commands matched the previous controller. Only the three thumb motors changed on the first differing command, during S09 final reach.")
    if first_fresh is not None:
        details.append(f"  - The fresh paired physics traces first differed at {first_fresh:.2f} s. The runs started with identical body states; only the fixed-input replay can isolate the first software difference from run-to-run physics variation.")
totals={}
for arm in ('control','independent_thumb'):
    group=[p[arm] for p in pairs]
    totals[arm]={k:sum(r[k] for r in group) for k in ('placed','drops','help','attempted')}
    totals[arm].update(requested=30,completed_shipments=sum(r['placed']==15 for r in group))
(study/'results.json').write_text(json.dumps(dict(totals=totals,pairs=pairs),indent=2)+'\n')
n=sum(p[a]['replay_ticks'] for p in pairs for a in ('control','independent_thumb'))
summary+=['','## What the hand actually did','']+details+['','## Checks and limits','',
          f'All {n:,} commands for these four shipments replayed exactly from the recorded robot sensors. The 32 full-length camera streams decoded at their terminal frames. The real-time controller ran on the i9-14900K; the RTX 5090 ran MuJoCo Warp. The study used zero new human-video, teleoperation or simulation training episodes. These two starts had been used during design.','',
          '[Frozen changes](waypoint.json) · [Study design](protocol.json) · [Per-order results and cameras](results.json) · [What happened at the D09 shelf](release/README.md) · [Full shipment with the support check and head inspection](integrated/README.md)']
(study/'README.md').write_text('\n'.join(summary)+'\n')
