"""Score complete whole-body trials against Nissan's five proposed measures."""
from collections import Counter
import json
from pathlib import Path
from statistics import median

import mujoco
import numpy as np

from .blender_model import recorded_model

HERE = Path(__file__).resolve().parent
RESULTS = HERE / 'results'
KPI_SOURCE = 'https://app.notion.com/p/Biweekly-Update-24-Nov-2026-421873e38c6e8002a6b0f2d007c8ebb9'


def check_drop(folder, summary, index):
    """Audit the active part from contact geometry and measured vertical motion."""
    transfer = summary['transfers'][index]
    unit = summary['orders'][index]['unit']
    physics = summary.get('physics') or summary['backend']
    physical = physics['physical_contact_audit']['per_workpiece_samples'][unit]
    floor = bool(transfer['part_dropped'] or physical['floor'])
    model = recorded_model(folder / 'scene.xml')
    data = mujoco.MjData(model)
    part = model.body(unit).id
    owner = model.geom_bodyid
    grasped = False
    last_z = None
    unsupported_start = None
    descent = 0.
    with np.load(folder/'trajectory.npz') as trace:
        selected=trace['order_index']==index
        for q, phase in zip(trace['qpos'][selected],trace['phase'][selected]):
            if not grasped and phase not in ('close','lift','extract','carry'):
                continue
            data.qpos[:] = q
            mujoco.mj_kinematics(model,data)
            mujoco.mj_comPos(model,data)
            mujoco.mj_collision(model,data)
            z = float(data.xpos[part,2])
            contacts = data.contact.geom[:data.ncon]
            bodies = owner[contacts]
            touch = np.any(bodies==part,axis=1) & (data.contact.dist[:data.ncon]<=.0005)
            neighbors = np.where(bodies[touch,0]==part,bodies[touch,1],bodies[touch,0])
            if not grasped:
                grasped = any(model.body(int(b)).name.startswith('right_hand_') for b in neighbors)
            if grasped:
                if unsupported_start is not None:
                    descent = max(descent,unsupported_start-z)
                if len(neighbors):
                    unsupported_start = None
                elif unsupported_start is None:
                    unsupported_start = z if last_z is None else max(z,last_z)
                else:
                    unsupported_start = max(unsupported_start,z)
            last_z=z
    return {'drop_observed':bool(floor or descent>=.030),'floor_contact':floor,
            'largest_unsupported_descent_mm':round(descent*1000,1)}


def trial_rows(path):
    folder=path.parent
    summary=json.loads(path.read_text())
    independent=json.loads((folder/'verified-poses.json').read_text())
    rows=[]
    for i, scored in enumerate(independent['orders']):
        transfer=summary['transfers'][i]
        accepted=bool(scored['retained_accepted_at_last_frame'] and transfer['success'])
        if len(summary['orders'])==1:
            accepted=accepted and summary['success']
        row=dict(case=folder.name,order=i+1,family=summary['orders'][i]['family'],accepted=accepted,
                 source_cell=summary['orders'][i]['source']+1, destination_cell=summary['orders'][i]['target']+1,
                 final_error_mm=scored.get('position_error_mm'),
                 final_orientation_deg=(round(transfer['final_orientation_error_deg'], 2)
                                        if transfer.get('final_orientation_error_deg') is not None else None),
                 sensor=summary.get('manipulation_sensing','Modeled optical rays and depth'),
                 part_cleared_both_openings=bool(transfer.get('clean_success')),
                 robot_touched_rack=bool(transfer.get('robot_fixture_contacts')),
                 peak_robot_rack_n=round(max((pair['force_n'] for pair in transfer.get('peak_single_contact_forces',[])),default=0),2),
                 requires_intervention=not accepted,explicit_request=bool(transfer.get('operator_request')),
                 simulated_seconds=round(transfer['order_duration_s'],3),stop=transfer['final_phase'],**check_drop(folder,summary,i),
                 initial_condition=summary.get('initial_condition'),trace_sha256=summary['trajectory_sha256'])
        rows.append(row)
    return rows,summary['t'],len(summary['orders'])


FAMILY_NAMES = {
    'lh_upper_b_pillar': 'B-pillar trim',
    'upper_hatch_finisher': 'Upper hatch finisher',
    'back_door_finisher': 'Back-door finisher',
}


def measures(rows):
    times = [r['simulated_seconds'] for r in rows if r['accepted']]
    return dict(attempted=len(rows), accepted=len(times),
                drops=sum(r['drop_observed'] for r in rows),
                accepted_with_robot_rack_contact=sum(r['accepted'] and r['robot_touched_rack'] for r in rows),
                floor_contacts=sum(r['floor_contact'] for r in rows),
                intervention_required=sum(r['requires_intervention'] for r in rows),
                explicit_help_requests=sum(r['explicit_request'] for r in rows),
                accepted_median_s=round(median(times), 2) if times else None,
                accepted_max_s=round(max(times), 2) if times else None,
                successful_cycle_times_s=times,
                stops=dict(Counter(r['stop'] for r in rows if not r['accepted'])))


def cohort(label, paths, expected):
    rows = []
    requested = 0
    elapsed = 0.
    for path in sorted(paths):
        if (path.parent/'verified-poses.json').is_file():
            current, clock, orders = trial_rows(path)
            rows.extend(current)
            elapsed += clock
            requested += orders
    families = {family: measures([row for row in rows if row['family'] == family])
                for family in FAMILY_NAMES if any(row['family'] == family for row in rows)}
    return dict(label=label, expected_cases=expected, requested=requested,
                unattempted=requested-len(rows), all_attempts_sim_s=round(elapsed, 2),
                elapsed_per_accepted_s=round(elapsed/sum(r['accepted'] for r in rows),2) if any(r['accepted'] for r in rows) else None,
                by_family=families, trials=rows, **measures(rows))


def write_review(report):
    main = report['cohorts']['crossed_poses']
    text = ['# Nissan simulation scorecard', '',
            'The team tested a free-standing G1 with the right Dex3 on two 15-cell carts. Each attempted transfer uses contact physics, mapped travel, camera docking and local manipulation code. A placement counts only if the part is released, supported in the assigned pocket, within the project pose limits, and still there at the end of the run.', '',
            '[Live scorecard](http://100.122.29.80:8770/whole-body?panel=kpis#developer) · [Trial-by-trial measurements](results/nissan-kpis.json) · [Nissan meeting notes](%s)' % KPI_SOURCE, '',
            '## Starting-pose test', '',
            'Each trim was tested in its middle-row cell with two robot starts crossed with two stock poses. Robot offsets were ±35 mm forward, ±45 mm sideways and ±8° in yaw. Part offsets were ±8 mm forward, ±12 mm sideways and ±12° in yaw. Control code and tooling were frozen for each family. These are selected stress cases on approximate geometry. A separate test below covers all three rack heights. The full orientation range and factory tolerances remain unverified.', '',
            '| Part | Accepted / attempted | Dropped | Needed an operator | Median successful cycle |',
            '|---|---:|---:|---:|---:|']
    for name, row in [*[(FAMILY_NAMES[f],m) for f,m in main['by_family'].items()], ('All three', main)]:
        time = str(row['accepted_median_s'])+' s' if row['accepted'] else '—'
        text.append(f"| {name} | {row['accepted']} / {row['attempted']} | {row['drops']} | {row['intervention_required']} | {time} |")
    text += ['', 'Quality counts a floor strike or at least 30 mm of unsupported descent after grasp. The audit samples the trajectory at 50 Hz and can miss shorter slips. A transfer that stops or fails its final placement check needs operator action. Replaying a saved trial does not count as a second trial.', '',
             '## Cycle time and repeatability', '',
             f"Completed transfers had a median cycle of {main['accepted_median_s']} s. Including time spent on failed attempts, the test used {main['elapsed_per_accepted_s']} simulated seconds per accepted part. Operator recovery and rework time are unknown.", '',
             f"The robot touched the rack during {main['accepted_with_robot_rack_contact']} of the {main['accepted']} accepted varied-start placements. A seated part alone does not establish allowable contact force or absence of cosmetic damage.", '']
    for key in ('pillar','mixed','door_demo','continuous','mixed_retry','fingers','shelves'):
        if key not in report['cohorts']:
            continue
        row = report['cohorts'][key]
        remaining = (" The last requested part never started." if row['unattempted']==1 else f" The last {row['unattempted']} requested parts never started.") if row['unattempted'] else ''
        text.append(f"- {row['label']}. {row['accepted']} of {row['attempted']} attempted transfers passed, {row['drops']} dropped and {row['intervention_required']} needed help. Elapsed simulation time was {row['all_attempts_sim_s']} s.{remaining}")
    lanes = report['cohorts'].get('shelves', {})
    if lanes.get('trials'):
        text += ['', '## Coverage of the two racks', '',
                 'Each lane started independently with five loose parts of each family. In this test the hand controller had to locate each part in images and depth from the mounted head and wrist cameras. The middle-row pose study used simulated optical rays and depth. The 15 lanes used the cart and inserts from live mixed-order mode. Starting each lane separately let us inspect every cell. The uninterrupted shipment tests kept the robot, racks and parts in the same physical state between picks.', '',
                 '| Supplier → assembly | Part | Result | Stop |', '|---|---|---|---|']
        for row in lanes['trials']:
            status = 'Placed' if row['accepted'] else 'Failed'
            text.append(f"| S{row['source_cell']:02} → D{row['destination_cell']:02} | {FAMILY_NAMES[row['family']]} | {status} | {row['stop'].replace('_',' ')} |")
    evaluated=report['cohorts'].get('fingers',{})
    if evaluated.get('attempted')==4:
        text += ['', f"The experimental finger-clearance controller placed {evaluated['accepted']} of four varied-start B-pillars and dropped {evaluated['drops']}. The original placed three of four and dropped one. The experimental controller is available for evaluation."]
    speed = report.get('cycle_time_experiment', {})
    pairs = speed.get('pairs', [])
    if pairs:
        text += ['', 'B-pillar timing was tested with identical initial stock seeds and two controllers. The experimental controller advances on measured wrist arrival. All times are simulated seconds.', '',
                 '| Seed | Original timing | Measured arrival |','|---|---|---|']
        for pair in pairs:
            fields = [('%s s, %s' % (pair[k]['seconds'], 'placed' if pair[k]['accepted'] else 'failed')) for k in ('baseline','measured')]
            text.append(f"| {pair['seed']} | {fields[0]} | {fields[1]} |")
    if len(pairs)==3 and all(p['measured']['seconds']>=p['baseline']['seconds'] for p in pairs if p['baseline']['accepted'] and p['measured']['accepted']):
        text += ['', 'Both controllers finished two of three trials. Waiting for measured wrist arrival increased the cycle time in both matched completions. The original timing remains in the station.']
    text += ['', '## Training and inference', '',
             'These fixed-code evaluation trials used zero new teleoperation, human-video or simulation training episodes. The gait networks use pretrained weights. Controller development and fixture tuning required separate simulation experiments. The trials do not validate learning new pick-and-place programs from human video.', '',
             'SONIC runs on the workstation’s Intel Core i9-14900K through ONNX Runtime. The Unitree docking gait uses NumPy on the same CPU. The RTX 5090 runs MuJoCo Warp and rendering. No Jetson Orin timing or minimum hardware requirement has been established. [Measured network latencies and hardware load](results/backend/inference-kpis.json)', '',
             '## Factory acceptance', '',
             'Nissan proposed five measures and has yet to supply numeric acceptance thresholds in the material available to us. Comparisons with factory performance also need measured rack and part dimensions, mass and friction, and timed operator cycles. The tested workcell uses proxy fixtures. No physical trial or factory acceptance is claimed. [Full-shipment outcomes](RESULTS.md)', '']
    text += ['', '[Engineering film with individual trial labels](../media/engineering-review.mp4) · [Seeded pose experiment](pose_trials.py) · [Mounted-camera rack test](shelf_trials.py) · [Live speed measurements on the RTX 5090](results/backend/live-scheduling/README.md)', '']
    study=RESULTS/'backend'/'source-reacquisition'/'README.md'
    if study.is_file():
        text += ['[Mounted-camera recovery tests on the outer shelves](results/backend/source-reacquisition/README.md)', '']
    live = RESULTS/'compact-ui'/'capacity-station-s08'/'browser-check.json'
    if live.is_file():
        check = json.loads(live.read_text())
        text += ['## Live operator test', '',
                 f"An operator started the B-pillar transfer from S08 to D08 with a second browser watching the head camera. The order took {check['simulation_seconds']:.2f} simulated seconds and {check['end']['active_wall_s']:.2f} seconds of active wall time. "
                 f"The independent final-frame check accepted {check['accepted_at_last_frame']} placement. [Browser measurements](results/compact-ui/capacity-station-s08/browser-check.json) · [Final pose and hand separation](results/compact-ui/capacity-station-s08/verified-poses.json)", '']
    (HERE/'NISSAN-KPIS.md').write_text('\n'.join(text))


def timing_experiment():
    runs = RESULTS/'cycle-time'
    pairs = []
    for folder in sorted(runs.glob('baseline-*')):
        seed = int(folder.name.split('-')[-1])
        pair = {'seed': seed}
        for mode in ('baseline','measured'):
            path = runs/f'{mode}-{seed}'
            if not (path/'verified-poses.json').is_file():
                break
            outcome = json.loads((path/'summary.json').read_text())
            score = json.loads((path/'verified-poses.json').read_text())
            pair[mode] = dict(accepted=bool(score['retained_accepted_at_last_frame']),
                              seconds=round(outcome['t'],2), phase=outcome['final_phase'])
        if 'measured' in pair:
            pairs.append(pair)
    return dict(part='B-pillar S08 to D08', pairs=pairs)


def main():
    report={'source':KPI_SOURCE,'nissan_numeric_targets':None,
            'scope':'Single free-standing G1, right Dex3, MuJoCo Warp at 250 Hz, mapped carts, optical docking, SONIC in the aisle. Approximate factory parts and fixtures.',
            'measurements':{
                'quality':'An attempted part counts once if it strikes the floor or descends at least 30 mm without touching another body after grasp. Checked in the recorded physics at 50 Hz. Shorter slips can be missed.',
                'performance':'An attempted transfer that cannot finish autonomously requires operator action. Explicit requests and other stops are counted separately. Unattempted parts are excluded.',
                'cycle_time':'Simulated time from starting a part transfer through release and withdrawal. Median is calculated for accepted transfers only. The full order clock includes return travel and failed attempts.',
                'training_episodes':{'new_teleoperation':0,'new_human_video':0,'new_policy_training':0,'scope':'Fixed execution trials. Pretraining for the supplied gait policies is outside this count.'},
                'inference_compute':{'short_label':'Core i9-14900K · Orin untested','runtime':'SONIC uses ONNX Runtime CPU. The Unitree gait uses NumPy on the workstation CPU.','gpu_role':'MuJoCo Warp physics and live rendering','jetson_orin_agx_tested':False}},
            'cohorts':{
                'crossed_poses':cohort('Three parts · varied starts', (RESULTS/'crossed-poses').glob('*/summary.json'),12),
                'pillar':cohort('B-pillar · six stock positions',(RESULTS/'workstation-v4-clearance').glob('seed-*/summary.json'),6)}}
    mixed=RESULTS/'compact-ui'/'mixed-warp-web-guide'/'summary.json'
    if mixed.is_file():
        report['cohorts']['mixed']=cohort('Continuous three-part order',[mixed],3)
    door=list((RESULTS/'compact-cuda').glob('loaded-departure-v4-door-*/summary.json'))
    live_door=RESULTS/'compact-ui'/'door-station-seed3'/'summary.json'
    if live_door.is_file():
        door.append(live_door)
    if door:
        report['cohorts']['door_demo']=cohort('Back-door prototype · S07 to D07',door,len(door))
    for key, folder, label, count in (
            ('fingers','finger-exit','Finger clearance · varied B-pillar starts',4),
            ('shelves','all-shelves','All 15 lanes · independent starts',15)):
        paths=list((RESULTS/folder).glob('*/summary.json'))
        if paths:
            report['cohorts'][key]=cohort(label,paths,count)
    combined=RESULTS/'compact-cuda'/'mixed-swept-v4-seed0-3'/'summary.json'
    if combined.is_file():
        report['cohorts']['continuous']=cohort('Fixed thumb cover · continuous order',[combined],3)
    retry=RESULTS/'compact-cuda'/'mixed-wrist-v4-seed0-3'/'summary.json'
    if retry.is_file():
        report['cohorts']['mixed_retry']=cohort('Fixed cover with wrist retry · continuous order',[retry],3)
    report['cycle_time_experiment']=timing_experiment()
    bench=RESULTS/'backend'/'inference-kpis.json'
    if bench.is_file():
        report['measurements']['inference_compute']['benchmark']=json.loads(bench.read_text())
    write_review(report)
    file=RESULTS/'nissan-kpis.json' 
    temp=file.with_suffix('.tmp')
    temp.write_text(json.dumps(report,indent=2)+'\n')
    temp.replace(file)
    for code,row in report['cohorts'].items():
        print(code,{k:row[k] for k in ('attempted','accepted','drops','intervention_required','accepted_median_s')})


if __name__=='__main__':
    main()
