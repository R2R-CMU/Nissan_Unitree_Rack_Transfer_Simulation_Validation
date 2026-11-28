"""Write a reviewable scorecard for one frozen 5090 sensor experiment."""
import argparse
from collections import Counter
import csv
from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
from statistics import median


MODES = (
    ('head-rgb', 'Head RGB'),
    ('head-rgbd', 'Head RGB + depth'),
    ('head-wrist-rgbd', 'Head + wrist RGB-D'),
)


def fraction(value, total):
    return f'{value}/{total} ({100*value/total:.1f}%)' if total else '—'


def table(rows, lines, modes):
    lines.extend([
        '| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |',
        '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |',
    ])
    for profile, label in modes:
        runs = [r for r in rows if r['profile']==profile]
        attempts = sum(r['attempted'] for r in runs)
        accepted = sum(r['accepted'] for r in runs)
        requested = sum(r['requested'] for r in runs)
        cycles = [o['cycle_seconds'] for r in runs for o in r['by_order']
                  if o['accepted'] and not o['operator_intervention']]
        shipments = [r for r in runs if r['kind']=='shipment']
        lines.append('| ' + ' | '.join([
            label,str(len(runs)),fraction(accepted,requested),fraction(len(cycles),requested),
            fraction(sum(r['drops'] for r in runs),attempts),
            fraction(sum(r['operator_interventions'] for r in runs),attempts),
            f'{median(cycles):.2f} s' if cycles else '—',
            fraction(sum(r['requested']==r['accepted'] and r['operator_interventions']==0
                         for r in shipments),len(shipments))
        ]) + ' |')


def check_matched_starts(rows, seeds, varied, modes=MODES, shipments_only=False):
    """Compare the actual initialized robot and ordered part poses across sensor setups."""
    expected=set()
    for seed in seeds:
        for profile,_ in modes:
            expected.add((seed,profile,'shipment',None))
            if shipments_only:
                continue
            for source in range(1,16):
                stamp=f'reel-to-real/onboard/{seed}/S{source:02d}'.encode()
                lane_seed=int.from_bytes(sha256(stamp).digest()[:4],'big') if varied else seed
                expected.add((lane_seed,profile,'lane',source))
    seen=set()
    starts={}
    for row in rows:
        orders=row['by_order']
        cells=[o['source'] for o in orders]
        if row['kind']=='shipment' and (sorted(cells)!=list(range(1,16)) or
                                        sorted(o['destination'] for o in orders)!=list(range(1,16))):
            raise ValueError(f"Incomplete rack order in {row['run_id']}")
        source=cells[0] if row['kind']=='lane' else None
        key=(row['seed'],row['profile'],row['kind'],source)
        if key in seen or key not in expected or (source is not None and len(cells)!=1):
            raise ValueError(f"Unexpected or repeated test in {row['run_id']}")
        seen.add(key)
        scene=(row['seed'],row['kind'],source)
        recipe=(row['initial_pose']['robot'],[(o['source'],o['destination'],o['family'],o['initial_pose']) for o in orders])
        if starts.setdefault(scene,recipe)!=recipe:
            raise ValueError(f"Camera setups have different starting poses in {row['run_id']}")
    return len(expected)


def scorecard(runs, cohort, seeds, folder, varied=False, profiles=None, shipments_only=False):
    folder.mkdir(parents=True,exist_ok=True)
    modes=[m for m in MODES if profiles is None or m[0] in profiles]
    active={profile for profile,_ in modes}
    cases=set(seeds)
    if varied and not shipments_only:
        for seed in seeds:
            for source in range(1,16):
                stamp=f'reel-to-real/onboard/{seed}/S{source:02d}'.encode()
                cases.add(int.from_bytes(sha256(stamp).digest()[:4], 'big'))
    rows=[r for r in runs if r['cohort']==cohort and r['seed'] in cases and r['profile'] in active
          and (not shipments_only or r['kind']=='shipment')]
    if not rows:
        raise ValueError('No terminal trials in requested cohort')
    revisions={r['revision'] for r in rows}
    if len(revisions)!=1:
        raise ValueError('The selected trials use different revisions.')
    expected=check_matched_starts(rows,seeds,varied,modes,shipments_only)
    lines=['# Nissan rack-to-rack simulation', '',
           f"Recorded on {datetime.now().astimezone():%Y-%m-%d %H:%M %Z}.",
           f"Experiment `{cohort}`, software `{next(iter(revisions))}`, seed blocks {', '.join(map(str,seeds))}.",
           f'{len(rows)} of {expected} planned runs have terminal scores.',
           f"The original head-camera recording is available for {sum(bool(r['policy_head']) for r in rows)}/{len(rows)} scored runs. "
           f"The full seven-view replay and the original head feed are available for {sum(bool(r['recording']) and bool(r['policy_head']) for r in rows)}/{len(rows)} at the time of this report."]
    wrist_runs=[r for r in rows if r['profile']=='head-wrist-rgbd']
    if wrist_runs and all('policy_wrist' in r for r in wrist_runs):
        lines.append(f"The original wrist images are available for {sum(bool(r['policy_wrist']) for r in wrist_runs)}/{len(wrist_runs)} wrist-equipped runs.")
    if not shipments_only:
        lines+=['','## Single-cell trials','',
                'Each cell starts from a freshly stocked 15-part scene. Each camera setup receives the same starting scene for each seed and cell.','']
        table([r for r in rows if r['kind']=='lane'],lines,modes)
    lines+=['','## Continuous 15-part orders','',
            'The G1 starts once and carries on from its last placement. When it calls for help the order stops. Remaining parts count against shipment completion.','']
    table([r for r in rows if r['kind']=='shipment'],lines,modes)
    if shipments_only:
        lines+=['','| Starting scene | Camera | Attempted / ordered | Unassisted placements | Outcome |',
                '| --- | --- | ---: | ---: | --- |']
        for row in sorted(rows,key=lambda r:(r['seed'],r['profile'])):
            station='http://100.122.29.80:8770/onboard?trial='+row['slug']+'&camera=policy-head'
            outcome='Completed' if row['full_shipment_without_help'] else row['stop'].replace('_',' ')
            lines.append(f"| [{row['seed']}]({station}) | {dict(modes)[row['profile']]} | {row['attempted']}/{row['requested']} | {row['completed_without_help']} | {outcome} |")
    stops=[(label,[r['sim_seconds'] for r in rows if r['kind']=='shipment' and
                   r['profile']==profile and not r['full_shipment_without_help']]) for profile,label in modes]
    if any(seconds for _,seconds in stops):
        lines.extend(['','Median simulated time until an unfinished order stopped was '+
                      ', '.join(f'{median(seconds):.2f} s ({label})' for label,seconds in stops if seconds)+'.'])
    if not any(r['kind']=='shipment' and r['full_shipment_without_help'] for r in rows):
        lines.extend(['','Full-order completion time is unmeasured because no 15-part order finished unaided.'])
    lanes=[r for r in rows if r['kind']=='lane']
    family_rows=rows if shipments_only else lanes
    lines+=['','## Which parts completed without help','',
            'Counts use all ordered parts, including any parts left on the rack when an order stopped.','',
            '| Part | '+' | '.join(label for _,label in modes)+' |',
            '| --- |'+' ---: |'*len(modes)]
    for key, label in (('lh_upper_b_pillar','B-pillar trim'),('upper_hatch_finisher','Upper hatch finisher'),
                       ('back_door_finisher','Back-door finisher')):
        values=[label]
        for profile,_ in modes:
            family=[o for r in family_rows if r['profile']==profile for o in r['by_order'] if o['family']==key]
            values.append(fraction(sum(o['accepted'] and not o['operator_intervention'] for o in family),len(family)))
        lines.append('| '+' | '.join(values)+' |')
    comparable={}
    for r in lanes:
        o=r['by_order'][0]
        if o['accepted'] and not o['operator_intervention']:
            comparable.setdefault((r['seed'],o['source'],o['destination']),{})[r['profile']]=o['cycle_seconds']
    complete=[group for group in comparable.values() if set(group)==active]
    if len(modes)>1 and complete:
        times=', '.join(f'{label} {median(g[profile] for g in complete):.2f} s' for profile,label in modes)
        lines.extend(['',f'Every camera setup completed {len(complete)} identical cell starts unaided. Median cycle times on those starts were {times}.'])
    elif len(modes)>1 and not shipments_only:
        lines.extend(['','No cell trial finished unaided from the same starting scene across every camera setup. A direct speed ranking is still open.'])
    lines+=['','## What stopped the robot','']
    failures=Counter(r['stop'] for r in rows if any(x['operator_intervention'] for x in r['by_order']))
    for why,n in failures.most_common():
        lines.append(f"- {why.replace('_',' ')} — {n} runs")
    drop_path=folder/(cohort+'-drop-phases.json')
    if drop_path.is_file():
        audit=json.loads(drop_path.read_text())
        scored_drops=sum(r['drops'] for r in rows)
        actual={(r['run_id'],o['source']) for r in rows for o in r['by_order'] if o['drop']}
        if (audit['cohort']==cohort and audit['scored_runs']==len(rows) and audit['scored_drops']==scored_drops
                and actual=={(o['run'],o['source']) for o in audit['drops']}):
            lines.extend(['','## When parts dropped','',
                          'The saved physics shows when each ordered part first reached the drop threshold. The robot used its own sensors during the run.','',
                          '| Phase at first recorded drop | Parts | Example |','| --- | ---: | --- |'])
            by_id={r['run_id']:r for r in rows}
            for phase,count in sorted(audit['criterion_phase'].items(),key=lambda item:(-item[1],item[0])):
                case=next((e for e in audit['drops'] if e['timing'] and e['timing']['phase']==phase),None)
                clip='—'
                if case:
                    run=by_id[case['run']]
                    camera='grip' if run['recording'] else 'policy-head'
                    at=max(0.,case['timing']['time_s']-1.)
                    clip=f"[S{case['source']:02d} at {at:.1f} s](http://100.122.29.80:8770/onboard?trial={run['slug']}&camera={camera}&time={at:.2f})"
                lines.append(f"| {phase.replace('_',' ').capitalize()} | {count} | {clip} |")
            lines.extend(['',f'[Times and cells for all {scored_drops} drops]({drop_path.name}).'])
    case_file=folder/(cohort+'-cells.csv')
    with case_file.open('w',newline='') as file:
        out=csv.writer(file)
        out.writerow(['run','profile','kind','seed','source','destination','family','attempted','physical_placement','dropped','help_required','seconds','terminal','lift_m','position_error_mm','traced_policy_head','all_rendered_views'])
        for r in sorted(rows,key=lambda v:(v['seed'],v['kind'],v['profile'],v['run_id'])):
            for o in r['by_order']:
                out.writerow([r['run_id'],r['profile'],r['kind'],r['seed'],o['source'],o['destination'],o['family'],o['attempted'],o['accepted'],o['drop'],o['operator_intervention'],o['cycle_seconds'],o['stop'],o.get('lift_m'),o.get('position_error_mm'),r['policy_head'],bool(r['recording'])])
    hardware=rows[0]['hardware']
    wrist=' The wrist setup adds a second RGB-D camera.' if 'head-wrist-rgbd' in active else ''
    options=rows[0]['provenance'].get('policy_options',{})
    markings='visible inspection marks'
    if options:
        markings='flat printed serial labels' if options.get('flush_serials') else 'raised colored inspection markers'
    if options.get('serial_stock') and not options.get('flush_serials'):
        markings+=' and printed serial labels'
    if options.get('mixed_workcell'):
        markings='flat serial labels on the B-pillar and back-door parts, and printed and colored marks on the hatch parts'
    training=[]
    for key,label in (('human_video','human video'),('teleoperation','teleoperation'),('simulation','simulation')):
        counts={(r.get('training_episodes') or {}).get(key) for r in rows}
        value='unreported' if None in counts else ' or '.join(str(v) for v in sorted(counts))
        training.append(f'{label} {value}')
    training_note='Training episodes reported for the task policy were '+', '.join(training)+'. Development trials and pretraining for the SONIC gait are counted separately.'
    lines+=['','## Sensors, compute and task timing','',
            f'Head RGB and aligned depth come from one camera housing.{wrist} All modes use motor encoders and the pelvis IMU. The workcell has a surveyed rack map and printed rack landmarks. The three proxy parts weigh 85–99 g and include a grasp feature and {markings}. Production trim dimensions, masses and grasp features remain unverified.',
            '',f"MuJoCo Warp ran on {hardware['physics_device']}. Robot-side perception and control ran on {hardware['inference_device']}. Jetson inference and factory cycle times are still unmeasured.",
            '', training_note,
            '', 'The test varies robot starts up to 55 mm forward/back, 80 mm sideways and 12° in yaw. Parts start up to 8 mm forward/back, 12 mm sideways and 12° in yaw within each source cell.',
            '', 'Cycle times use the simulation clock. A physical placement requires right-hand contact, more than 20 mm of lift, release and support in the assigned pocket. The engineering scoring limits are less than 50 mm position error, at most 20° rotation error and at most 15° tilt. At inspection the part must move slower than 25 mm/s and 0.15 rad/s. The scorer checks again at the end of a shipment. Drops and help requests use attempted parts as their denominator. A drop means floor contact or at least 30 mm of unsupported descent before the order stopped. Short slips onto a shelf can require help without meeting that drop threshold.',
            '', 'A team equipment email identifies the G1 camera as a D435i and mentions a temporary change to its mount. The simulator uses nominal head-camera geometry and aligned depth. The installed camera pose, reflective trim, rack geometry and friction still need measurement. Nissan has yet to supply numeric acceptance thresholds.',
            '', f'Per-cell measurements are in [{case_file.name}]({case_file.name}).',
            '', '[Open the recorded runs in the team station](http://100.122.29.80:8770/onboard#developer).']
    out=folder/(cohort+'-scorecard.md')
    out.write_text('\n'.join(lines)+'\n')
    print(out)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('station_json',type=Path)
    p.add_argument('folder',type=Path)
    p.add_argument('--cohort',required=True)
    p.add_argument('--seeds',type=int,nargs='+',required=True)
    p.add_argument('--profiles',choices=dict(MODES),nargs='+')
    p.add_argument('--vary-lane-starts', action='store_true')
    p.add_argument('--shipments-only', action='store_true',help='Compare continuous full-rack orders for each seed and camera.')
    a=p.parse_args()
    scorecard(json.loads(a.station_json.read_text())['runs'],a.cohort,a.seeds,a.folder,a.vary_lane_starts,a.profiles,a.shipments_only)
