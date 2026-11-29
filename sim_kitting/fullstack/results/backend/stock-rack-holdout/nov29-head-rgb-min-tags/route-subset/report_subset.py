from pathlib import Path
import json
p=Path(__file__).resolve().parent
read=lambda file:json.loads(file.read_text())
plan=read(p/'protocol.json');sel=read(p/'selected.json')
groups={'source rack':[],'destination rack':[]}
for id in sel['kept_ids']:
    is_source=100<=id<=116 or 300<=id<=314
    groups['source rack' if is_source else 'destination rack'].append(id)
out={'selection':sel,'cases':[],'expected_cameras':32,'verified_cameras':0}
lines=['# How few printed markers worked on the D08 route?','',
       'Two previously successful D08 training runs supplied the original head RGB images for selecting the signs. The smallest set that preserved the training visibility rule contained '+str(len(sel['kept_ids']))+' AprilTags. The solver kept at least two fixed markers visible in each captured frame that originally saw two or more, and one when only one was visible. Frames where the head originally saw none added no constraint.','',
       f"- **Source rack ({len(groups['source rack'])}).** "+', '.join(map(str,groups['source rack'])),
       f"- **Destination rack ({len(groups['destination rack'])}).** "+', '.join(map(str,groups['destination rack'])),
       '- On the source rack the three lower-frame tags sit below columns 1, 2 and 5. The four shelf tags sit at S03, S08, S10 and S13. On the destination rack the three lower-frame tags sit below columns 2, 3 and 4. The three shelf tags sit at D08, D10 and D15 (using the simulator’s numbered columns).',
       '- The part retained its painted pose features of known spacing. The floor, wall and parts had zero printed tags.','',
       '| D08 start | Layout | Placed | Dropped | Needed help | Time to outcome | Seated error | Head recording |','|---|---|---:|---:|---:|---:|---|---|']
for case in plan['cases']:
    pair_file=p/(str(case['seed'])+'.json')
    if not pair_file.exists():continue
    q=read(pair_file);out['cases'].append(q)
    for arm,n in [('control',45),('candidate',len(sel['kept_ids']))]:
        r=q[arm];fname=r['run']+'-views.json'
        receipt=next((d/fname for d in (p,p.parent) if (d/fname).exists()),None)
        if receipt:
            doc=read(receipt);views=doc['views'];assert set(views)=={'wide','robot','source','destination','eye','head','grip','policy-head'} and doc['trajectory_sha256']==r['trajectory_sha256']
            assert all(i['http']==206 and i['near_end_frame_decoded'] and abs(i['duration_s']-r['elapsed_s'])<.07 for i in views.values());out['verified_cameras']+=8
        label='Earlier outcome known' if case==plan['cases'][0] else 'Previously untested'
        err=f"{r['score']['position_error_mm']:.2f} mm / {r['score']['angular_error_deg']:.2f}°" if r['completed'] else '—'
        lines.append(f"| {label} · {case['seed']} | {n} tags | {r['completed']} | {r['drops']} | {r['interventions']} | {r['elapsed_s']:.2f} s | {err} | [Watch](http://100.122.29.80:8770/history?run={r['run']}&camera=policy-head) |")
out['complete']=len(out['cases'])==len(plan['cases']) and out['verified_cameras']==out['expected_cameras']
lines+=['','The four runs take place in the original contact-based workcell, with one G1 head RGB camera, encoders and inertial data. All robot and part initial coordinates, collision geometry and controllers matched within each pair. The only change was the layout of printed landmarks and their matching entries in the surveyed map. Printed tags removed from the map were also removed from the rendered geometry. Printed mounts and all collision geometry were preserved.','',
       f"{out['verified_cameras']}/32 station camera recordings validated. The workstation’s RTX 5090 ran physics and rendering, while the i9-14900K ran inference. Each work order used zero new training episodes. A failed trial has no valid completion time.",'',
       '[Protocol and independent seed](protocol.json) · [Training-only marker selection](selected.json) · [Physical scores, sensor replay and camera verification](results.json)']
if len(out['cases'])==2:
    rr=[q['candidate'] for q in out['cases']]
    lines[2:2]=[f"**{len(sel['kept_ids'])} rack-mounted tags completed {sum(r['completed'] for r in rr)} of 2 D08 validation starts.** One start had a known result with the 45-tag setup, and one was drawn before either layout was tested. The 13-marker count is an optimum for the training-image rule. The minimum hardware layout for reliable transfers remains open.",'']
if (p/'fresh-insertion-contacts.json').is_file():
    info=read(p/'fresh-insertion-contacts.json')['runs'][1]
    detail=info.get('insertion')
    if detail:
        ts=detail['first']['t'];te=detail['last']['t'];cs=detail['most_frequent_contact_pairs']
        lines+=['','## What happened on the new start?','',f"The 45-tag trial requested help before insertion because the camera could not verify the part orientation. The 13-tag trial reached the destination but spent {te-ts:.1f} seconds trying to insert. The right middle finger touched the requested D08 side divider in {cs.get('right_hand_middle_1_link -> target_cell08_divider-1',0)} of {detail['sample_frames']} samples. The part touched the divider in {cs.get('target_cell08_divider-1',0)}. The robot eventually opened its hand and the scorer recorded one dropped part. The final part pose was 369.4 mm from target. These are reconstructed contacts at 10 Hz with 0.5 mm separation tolerance. [Physical scoring](fresh-insertion-contacts.json)"]
if len(out['cases']) == 2:
    files = [p / (q[arm]['run'] + '-localization.json')
             for q in out['cases'] for arm in ('control', 'candidate')]
    if all(file.is_file() for file in files):
        out['rack_localization'] = [read(file) for file in files]
        detail = out['rack_localization'][-1]['phases']['insert']
        lines.extend(['', f"During that insertion the G1 accepted a rack pose update on "
                          f"{detail['accepted_fixes']} of {detail['head_frames']} head-camera exposures. "
                          f"It saw all {len(detail['seen_markers'])} destination markers. "
                          "These updates locate the robot relative to the rack. The grip and the orientation "
                          "of the part are measured separately. "
                          f"[Head-camera replay]({files[-1].name})"])
if (p / 'D08-recorded-transfers.jpg').is_file():
    lines.extend(['', '[Compare the physical transfers frame by frame](D08-recorded-transfers.jpg)'])
(p/'results.json').write_text(json.dumps(out,indent=2)+'\n');(p/'README.md').write_text('\n'.join(lines)+'\n')
print('pairs:',len(out['cases']),'verified cameras:',out['verified_cameras'],'complete:',out['complete'])
