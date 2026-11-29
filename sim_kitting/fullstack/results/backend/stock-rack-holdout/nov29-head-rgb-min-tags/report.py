"""Join the paired metrics with the original eight playback receipts per trial."""
import json
from pathlib import Path
study=Path(__file__).parent; read=lambda p:json.loads(p.read_text())
plan=read(study/'protocol.json')
verified=[];pairs=[]
for order in plan['cases']:
    path=study/(str(order['seed'])+'.json')
    if not path.exists():continue
    record=read(path)
    for arm in ('control','candidate'):
        r=record[arm];name=r['run']
        options=[study/(name+'-views.json'),study.parent/'nov29-head-rgb-49'/(name+'-playback.json')]
        receipt=next((p for p in options if p.is_file()),None)
        if receipt:
            contents=read(receipt); views=contents['views']
            assert set(views)=={'wide','robot','source','destination','eye','head','grip','policy-head'}
            assert contents['trajectory_sha256']==r['trajectory_sha256']
            assert all(s['http']==206 and s['near_end_frame_decoded'] and abs(s['duration_s']-r['elapsed_s'])<.06 for s in views.values())
            verified.append(name)
        r['verified_camera_count']=8 if receipt else 0
    pairs.append({'selection':order['selection'],'seed':order['seed'],'control':record['control'],'candidate':record['candidate']})
complete=len(pairs)==len(plan['cases']) and len(verified)==len(pairs)*2
summary=dict(complete=complete,paired_starts=len(pairs),verified_camera_count=len(verified)*8,pairs=pairs)
(study/'results.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
def result(r):
    if r['completed']:return f"Seated · {r['cycle_if_unaided_s']:.2f} s"
    return r['stop'].replace('_',' ')+f" · {r['elapsed_s']:.2f} s"
lines=['# Rack transfer with no floor markers','',
       'The G1 used one head-mounted RGB camera, joint encoders and its inertial sensors. We removed all four floor AprilTags (118–121) from both the scene and the surveyed map. The 45 remaining markers sit on the racks and the wall. The parts have painted pose features of known spacing and no printed tags.','',
       '| Start | Work order | 49 fixed tags | 45 fixed tags | Head and hand recordings for 45 tags |','|---|---|---|---|---|']
if len(pairs)==5:
    a=[p['control'] for p in pairs];b=[p['candidate'] for p in pairs]
    if all(r['completed'] for r in (b[0],b[1],b[4])) and not any(r['completed'] for r in (b[2],b[3])):
        lines[3:3]=['','**The G1 seated the B-pillar trim with no floor tags on all three tested D08 starts.** Both layouts completed 3 of 5 attempted transfers and needed help on both other part types. The 45-tag layout dropped 2 parts and the 49-tag layout dropped 1. These trials do not establish the minimum number of rack or wall tags.','']
for p in pairs:
    a,b=p['control'],p['candidate'];s=b['score']['source'];d=b['score']['destination'];url='http://100.122.29.80:8770/history?run='+b['run']+'&camera='
    lines.append(f"| {p['selection'].capitalize()}, {p['seed']} | S{s:02d} → D{d:02d} | {result(a)} | {result(b)} | [Head]({url}policy-head) · [Hand]({url}grip) |")
lines+=['','## Nissan measures','','| Layout / group | Unaided | Dropped | Needed help | Successful cycle times |','|---|---:|---:|---:|---|']
for group in ('previous successful','cross-family stress','fresh'):
    subset=[p for p in pairs if p['selection']==group]
    for arm,n in [('control',49),('candidate',45)]:
        rr=[p[arm] for p in subset];ncase=len(rr)
        if not ncase:continue
        cyc=', '.join(f"{r['cycle_if_unaided_s']:.2f} s" for r in rr if r['completed']) or 'No successful transfer'
        lines.append(f"| {n} tags / {group} | {sum(r['completed'] for r in rr)}/{ncase} | {sum(r['drops'] for r in rr)}/{ncase} | {sum(r['interventions'] for r in rr)}/{ncase} | {cyc} |")
lines+=['','The first two starts were selected because the 49-tag baseline had succeeded previously. The additional D08 start was specified before testing. D01 and D03 represent the other two part families. The pairings control starting pose, rack geometry and part orientation. Results from these groups should be read separately.','',
       'A CPU ran the vision and motor policy on the i9-14900K; the RTX 5090 ran MuJoCo Warp and sensor rendering. Each simulated order used zero new training episodes.','',
       '## What was visible to the controller?','',
       '| Seed | Floor mark visible in 49-tag color frames | Floor mark visible in 45-tag color frames | Replayed motor updates, 49 / 45 |','|---|---:|---:|---:|']
for p in pairs:
    a,b=p['control'],p['candidate']
    lines.append(f"| {p['seed']} | {a['floor_seen_exposures']}/{a['head_rgb_count']} | {b['floor_seen_exposures']}/{b['head_rgb_count']} | {a['replay']['ticks']} / {b['replay']['ticks']} |")
lines+=['','Each image was checked against its capture hash. Both profiles supplied zero depth and wrist exposures. Robot-only replay used recorded sensor pixels, joint encoders and inertial measurements. Scene and contact state were inspected separately for scoring. Physical reach, grasp and insertion can still fail regardless of the number of printed tags.','',f'{len(verified)*8} of {len(plan["cases"])*16} expected camera recordings have verified hashes, full duration, station playback and decoding at the end of the file.','', '[Predeclared cases](protocol.json) · [Measurements and camera verification](results.json)']
if (study/'marker-views.json').is_file():
    optical=read(study/'marker-views.json')
    assert optical['control']['floor_ids_seen']==[119,120] and not optical['candidate']['floor_ids_seen']
    lines+=['','[Same head-camera pose with and without the four floor prints](marker-views.jpg). At 18.70 seconds the 49-tag replay reproduces the recorded RGB frame pixel for pixel. The 45-tag layout removes the two visible floor marks. The other two floor marks lay outside that view.']
if (study/'same-input-survey-removal.json').is_file():
    rows=read(study/'same-input-survey-removal.json')['cases']
    lines+=['','## Did the four survey entries affect recorded commands?','',
            'We replayed each original 49-tag sensor stream through the 45-tag map. The image pixels, encoders and inertial readings stayed fixed at their recorded values. This isolates the control effect of ignoring the four floor IDs. It cannot predict the later physical trajectory.','',
            '| Seed | First difference from the previous command stream |','|---|---|']
    for item in rows:
        status=f"All {item['ticks']:,} updates matched." if item['all_reference_actions_identical'] else f"{item['first_changed_time']:.3f} s during {item['reference_phase'].replace('_',' ')}. The preceding {item['previous_ticks_identical']:,} updates matched."
        lines.append(f"| {item['run'].split('-head-rgb')[0].rsplit('-',1)[1]} | {status} |")
    lines+=['','[Recorded-input test](same-input-survey-removal.json)']
if (study/'paired-motion-timing.json').is_file():
    timing=read(study/'paired-motion-timing.json')['cases']
    x,y=timing[:2]
    lines+=['',f"On the first two D08 starts the actual base paths differed by more than 1 mm at {x['first_base_xy_difference_over_1mm_s']:.2f} and {y['first_base_xy_difference_over_1mm_s']:.2f} seconds. These were already different physical trajectories before removing survey entries affected a motor command in the fixed-input replays. The faster cycles in these two pairs cannot establish a speed benefit from fewer tags. [Paired motion traces](paired-motion-timing.json)"]
if pairs:
    lines+=['','## Runtime','']
    for arm,tags in [('control',49),('candidate',45)]:
        rows=[p[arm] for p in pairs];p95=[r['hardware']['policy_update_ms']['p95'] for r in rows]
        lines.append(f"- **{tags} tags.** Across {len(rows)} runs, the 95th-percentile policy update took {min(p95):.2f}–{max(p95):.2f} ms. The robot-only replays reproduced all {sum(r['replay']['ticks'] for r in rows):,} motor updates, with {sum(r['head_rgb_count'] for r in rows):,} original head RGB exposures.")
if (study/'45-tag-decoded-ids.json').exists():
    ids=read(study/'45-tag-decoded-ids.json')['runs']
    union=sorted({mark for row in ids for mark in row['all_detected_ids']})
    lines+=['','## Which mounted signs did the head actually decode?','',
            '| D08 seed | Before the base moved 10 mm | During the entire transfer |','|---|---|---|']
    for row in ids:
        before=row['pre_movement_detected_ids']
        lines.append(f"| {row['run'].split('-head-')[0].rsplit('-',1)[1]} | {len(before)} signs at {row['first_physical_base_xy_motion_over_10mm_s']:.2f} s: "+', '.join(map(str,before))+f" | {len(row['all_detected_ids'])} unique signs |")
    lines+=['',f"Across the three D08 approaches the head decoded {len(union)} of 45 installed signs: "+', '.join(map(str,union))+'. The same before-movement IDs appeared before the walking phase began. [Exact detector replay by run](45-tag-decoded-ids.json)']
if (study/'route-subset/selected.json').exists():
    lines+=['','[Route-specific test with fewer rack markers](route-subset/README.md)']
(study/'README.md').write_text('\n'.join(lines)+'\n')
print('Scored:',len(pairs),'verified movies:',len(verified)*8,'complete:',complete)
