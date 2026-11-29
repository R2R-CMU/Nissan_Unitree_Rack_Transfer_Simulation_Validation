"""Match physical setup, initial state, sensor paths and recordings for all three cases."""
import json
from hashlib import sha256
from pathlib import Path
import sys
from xml.etree import ElementTree
import mujoco
import numpy as np

study=Path(__file__).resolve().parent
stock=study.parent
sys.path[:0]=[str(stock/'nov29-no-part-tags'),str(stock/'nov29-tag-layout'),str(stock.parents[2])]
import trial
from verify_layout import count,physics_signature
from onboard_drop_audit import first_drop


def load(f):
    return json.loads(f.read_text())


def digest(f):
    return sha256(f.read_bytes()).hexdigest()


def normalized_files(folder, tree):
    xml=(folder/'scene.xml').read_text()
    doc=ElementTree.fromstring(xml)
    mesh=Path(doc.find('compiler').get('meshdir'))
    files={}
    for node in doc.iter():
        if node.get('file'):
            f=Path(node.get('file'))
            if not f.is_absolute():f=mesh/f
            files[str(f.relative_to(tree))]=digest(f)
    return xml.replace(str(tree),'ROOT'),files,(folder/'robot-calibration.xml').read_text().replace(str(tree),'ROOT')


plan=load(study/'protocol.json')
pairs=[]
for case in plan['cases']:
    pair=dict(case=case)
    folders=[trial.run_folder(plan[k],case) for k in ('control','candidate')]
    trees=[trial.deployments/('onboard-frozen-'+plan[k]) for k in ('control','candidate')]
    scores=[load(d/'onboard-score.json') for d in folders]
    assert normalized_files(folders[0],trees[0])==normalized_files(folders[1],trees[1])
    assert load(folders[0]/'work-order.json')['orders']==load(folders[1]/'work-order.json')['orders']
    prov=[s['provenance'] for s in scores]
    assert prov[0]['policy_options']==prov[1]['policy_options'] and scores[0]['initial_pose']==scores[1]['initial_pose']
    assert prov[0]['code_sha256'].keys()==prov[1]['code_sha256'].keys()
    delta={k for k,h in prov[0]['code_sha256'].items() if prov[1]['code_sha256'][k]!=h}
    assert delta=={'onboard_hatch_withdrawal.py'}
    assert prov[1]['code_sha256']['onboard_hatch_withdrawal.py']==(study/'controller.sha256').read_text().split()[0]
    geometry=[physics_signature(d/'scene.xml') for d in folders]
    tags=[count(d/'scene.xml') for d in folders]
    assert geometry[0]==geometry[1] and tags[0]==tags[1] and max(tags[0])<400 and len(tags[0])==49
    for i,key in enumerate(('control','candidate')):
        folder=folders[i];raw=scores[i]
        assert raw['requested']==raw['attempted']==1 and raw['seed']==case['seed'] and raw['profile']==plan['profile']
        assert raw['provenance']['audit_passed'] and raw['provenance']['physics_resets']==0
        assert raw['provenance']['vision']['gait']=='sonic-aisle'
        row=raw['by_order'][0]
        assert (row['source'],row['destination'],row['family'])==(case['source'],case['destination'],'upper_hatch_finisher')
        if row['accepted']:
            assert row['in_assigned_pocket'] and row['physically_released'] and row['rest_speed_m_s']<.025
        hardware=raw['hardware'];training=raw['training_episodes']
        assert '5090' in hardware['physics_device'] and not any(training.values())
        replay=load(folder/'sensor-replay.json')
        assert replay['passed'] and replay['max_command_delta']==0 and replay['dark_camera_replay']['stop']=='head_localization_unavailable'
        assert replay['robot_bus_sha256']==prov[i]['robot_bus_sha256']==digest(folder/'robot-bus.npz')
        receipt=load((study/(folder.name+'-views.json')) if i else (stock/'nov29-no-part-tags/all-cells'/(folder.name+'-playback.json')))
        assert receipt['trajectory_sha256']==prov[i]['trajectory_sha256']==digest(folder/'trajectory.npz')
        assert set(receipt['views'])=={'wide','robot','source','destination','eye','head','grip','policy-head'}
        assert all(v['http']==206 and v['near_end_frame_decoded'] and abs(v['duration_s']-raw['sim_seconds'])<.045 for v in receipt['views'].values())
        measured=load(study/(folder.name+'-evidence.json'))
        assert measured['sensor_replay']['ticks']==replay['ticks']
        assert measured['sensor_replay']['frames']==replay['checked_exposures']
        model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
        with np.load(folder/'trajectory.npz') as t:
            trace={k:t[k] for k in ('qpos','phase','time','order_index')}
            drop=first_drop(model,trace,0,row['source'])
        assert bool(drop)==row['drop']
        arm=dict(run=folder.name,seconds=raw['sim_seconds'],stop=raw['stop'],row=row,drops=raw['drops'],help=raw['operator_interventions'],
                 success=raw['completed_without_help'],training=training,hardware=hardware,real_time_factor=raw['real_time_factor'],
                 physical=measured['physics_contact_scoring'],pad_contacts=load(study/(folder.name+'-surfaces.json'))['by_phase'],loss_cues=load(study/(folder.name+'-cues.json')),replay=replay,exact_input_preload=measured['sensor_replay'],
                 first_drop=drop,initial_state_sha256=measured['initial_state_sha256'],recordings=receipt['views'])
        pair[key]=arm
    assert pair['control']['initial_state_sha256']==pair['candidate']['initial_state_sha256']
    pair['matched_physical_model']=geometry[0]
    pairs.append(pair)
totals={}
for label in ('control','candidate'):
    arms=[x[label] for x in pairs]
    totals[label]={k:sum(a[k] for a in arms) for k in ('success','drops','help')}
(study/'results.json').write_text(json.dumps(dict(pairs=pairs,totals=totals),indent=2)+'\n')
lines=['# Keeping the hatch in the right hand','',
       'Extra finger pressure kept the lower-row hatch between opposing fingers for about one extra second during withdrawal. That part still slipped. Both controllers dropped all three hatches. This test gives no reason to switch the default grip.','',
       'The G1 uses three finger encoders to sense when the thumb and an opposing finger stop moving freely during closure. The candidate then increases the closing command gradually on those joints if they unload. All three orders used one head RGB-D camera, encoders and IMU, on the original 49-tag rack with painted features and zero part stickers.','',
       '| Order | Grasp | Opposed contact during lift | Opposed contact during final 0.5 s of withdrawal | Longest continuous hold after clearing source and moving 100 mm | Order result |',
       '|---|---|---:|---:|---:|---|']
for pair in pairs:
    c=pair['case']
    for key,title in (('control','Original'),('candidate','Added preload')):
        a=pair[key];v=a['physical'];s=v['by_phase'].get('lift',{'opposed':0,'ticks':0})
        role=f"S{c['source']:02d} → D{c['destination']:02d}"
        url='http://100.122.29.80:8770/history?run='+a['run']+'&camera=grip'
        late=f"{v['last_half_second_of_withdrawal_opposed']}/{v['last_half_second_of_withdrawal_samples']}" if v['last_half_second_of_withdrawal_samples'] else 'Did not withdraw'
        lines.append(f"| {role} | [{title}]({url}) | {s['opposed']}/{s['ticks']} ticks | {late} | {v['longest_opposed_free_of_source_and_100mm_out_s']:.2f} s | {a['stop'].replace('_',' ')}, {a['seconds']:.2f} s |")
lines+=['','The hold measure requires simultaneous thumb and index or middle finger contact, zero contact between the part and the source rack, and at least 100 mm of outward travel from its initial position. Scoring uses the physics trajectory after the order. These signals are unavailable to the controller.','',
        '| Controller | Unaided | Dropped | Required help | Successful cycle time |',
        '|---|---:|---:|---:|---|']
for key,title in (('control','Original'),('candidate','Added preload')):
    g=totals[key];seconds=[a[key]['row']['cycle_seconds'] for a in pairs if a[key]['success']]
    cycles=', '.join(f'{s:.2f} s' for s in seconds) or 'No completed orders'
    lines.append(f"| {title} | {g['success']}/3 | {g['drops']}/3 | {g['help']}/3 | {cycles} |")
lines+=['','## What the encoders changed','']
for pair in pairs:
    a=pair['candidate'];c=pair['case'];obs=a['exact_input_preload'];ctr=pair['control']['exact_input_preload']
    action=(f"engaged at {obs['armed_s']:.2f} s with a maximum added travel of {obs['maximum_extra_rad']:.3f} rad" if obs['armed_s'] is not None else 'never engaged')
    when=f"{ctr['first_bias']['t']:.2f} s" if ctr['first_bias'] else "never"
    lines.append(f"- S{c['source']:02d} (seed {c['seed']}). Preload {action}. Applying the candidate to the original sensor recording first altered its output at {when}.")
lines+=['','## When the hand lost the hatch','',
        '| Source | Grasp | Last opposing contact during withdrawal | Camera inspection began | Help requested after loss | Earlier indication from signed encoder lag |',
        '|---|---|---:|---:|---:|---:|']
for pair in pairs:
    for key,label in (('control','Original'),('candidate','Added preload')):
        a=pair[key];cue=a['loss_cues']
        if not cue['source_loss']:continue
        latency=cue['signed_command_residual']['latency_from_last_opposition_s']
        lines.append(f"| S{pair['case']['source']:02d} | {label} | {cue['last_grasp_faces_opposed_s']:.2f} s | {cue['inspection_began_s']:.2f} s | {cue['help_after_last_opposition_s']:.2f} s | {latency:.2f} s after loss |")
lines+=['','Opposing contact here requires contact on the pickup boss with normals pointing more than 120° apart. During withdrawal, both grips pinched the two faces perpendicular to the pickup face’s local x-axis. On S03 with extra preload, the hatch and the source rack still touched for 41/166 withdrawal samples. On S12, the pickup face still touched the shelf at the last opposing fingertip contact. S09 kept both fingers on the pickup boss through the entire withdrawal in both runs and failed later at placement.',
        '', 'The current camera-and-encoder load inspection requested help several seconds after the source slip. The current encoder check compares absolute joint error to the original closing angle. With added preload, the fingers can move past that angle and still appear loaded. In these two slipping trials a retrospective check against the *actual commanded angle*, using the signed direction of closing, recognized 250 ms of unloading within 0.36 s of the last opposing contact. It did not trigger during the S09 withdrawal. This diagnostic did not control the robot. An earlier alarm could shorten the wait for help after the hatch slips.']
stats=[p[k] for p in pairs for k in ('control','candidate')]
lines+=['',f"All {sum(a['replay']['ticks'] for a in stats):,} commands reproduced from the robot's sensors. All 48 camera films passed trajectory, duration and near-end frame checks. All six orders used zero new training episodes of any type. Vision and inference ran on the i9-14900K, with MuJoCo Warp and camera rendering on the RTX 5090. Jetson inference remains unmeasured.",'',
        'The comparison uses three known starts and one upper hatch geometry. Fresh contact trajectories can vary on the GPU even from identical initial states. Counts describe these runs only.','',
        '[Registered cases and tolerances](protocol.json) · [Full scores, motor replay and cameras](results.json)']
(study/'README.md').write_text('\n'.join(lines)+'\n')
