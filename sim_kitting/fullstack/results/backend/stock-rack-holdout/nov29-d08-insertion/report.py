"""Summarize all paired orders after independently checking contact, actuation and filming."""
from pathlib import Path
import json

p=Path(__file__).resolve().parent
read=lambda path:json.loads(path.read_text())
plan=read(p/'protocol.json')
output={'complete':False,'pairs':[],'verified_cameras':0,'required_cameras':48}
rows=[]
for case in plan['cases']:
    path=p/(str(case['seed'])+'.json')
    if not path.exists():continue
    pair=read(path)
    for arm in ('control','candidate'):
        r=pair[arm]
        diagnostic=p/(r['run']+'-diagnostic.json')
        if diagnostic.is_file():
            raw=read(diagnostic)
            samples=[x for x in raw['samples'] if x['sensor']['phase']=='insert']
            near=[x for x in samples if x['divider_contact']]
            warning=[x for x in samples if abs(x['sensor']['part'][1])>.035 or .1125-abs(x['sensor']['middle'][1])<.045]
            r['audit']={
                'diagnostic':diagnostic.name,'insertion_sample_frames':len(samples),
                'divider_contact_frames':len(near),
                'hand_divider_frames':sum(any(link.startswith('right_') for link in x['divider_contact']) for x in near),
                'part_divider_frames':sum('part_08' in x['divider_contact'] for x in near),
                'first_any_divider_contact':near[0] if near else None,
                'first_geometric_warning':warning[0] if warning else None,
                'insert_time_range_s':[samples[0]['t'],samples[-1]['t']] if samples else [],
                'clearance_events':raw.get('clearance_events',[])}
        receipt=r['run']+'-views.json'
        doc=next((folder/receipt for folder in (p,p.parent/'nov29-head-rgb-min-tags/route-subset') if (folder/receipt).is_file()),None)
        if doc:
            media=read(doc)
            assert media['trajectory_sha256']==r['trajectory_sha256']
            assert set(media['views'])=={'policy-head','wide','robot','source','destination','eye','head','grip'}
            assert all(v['http']==206 and v['near_end_frame_decoded'] and abs(v['duration_s']-r['time_s'])<.07 for v in media['views'].values())
            output['verified_cameras']+=8
            r['playback']=str(doc.relative_to(p.parent))
        q=r['score']
        played=f"[Head camera](http://100.122.29.80:8770/history?run={r['run']}&camera=policy-head)"
        state='Seated' if r['completed'] else r['stop']
        rows.append(f"| {case['seed']} | {'Clearance gate' if arm=='candidate' else 'Original'} | {state} | {r['drops']} | {r['help']} | {r['time_s']:.2f} s | {played} |")
    parity=p/(str(case['seed'])+'-same-input.json')
    if parity.is_file():
        pair['same_input_test']=read(parity)
    output['pairs'].append(pair)
output['complete']=(len(output['pairs'])==len(plan['cases']) and output['verified_cameras']==48 and
                    all('audit' in q[k] for q in output['pairs'] for k in ('control','candidate')))
text=['# Keeping the right hand clear of the D08 side divider','',
      'The G1 carries an upper B-pillar trim from S08 to D08 in the original rack. The comparison uses the same 13 rack-mounted AprilTags, a single head RGB camera, joint encoders and an IMU. The opening is 225 mm wide. The two longitudinal supports, part markings and all collision geometry match across layouts.','',
      'The original controller moves forward as the insertion clock advances. The candidate checks the lateral position of the held part and right middle finger using the last head-camera grip measurement and encoder readings. When the part is more than 35 mm off center or the middle-finger reference is within 45 mm of a divider, the robot pauses forward motion and shifts its stance. It resumes when the part is within 22 mm of center and finger clearance exceeds 53 mm. A continuous 12-second hold prompts the operator to help. The final seating target is identical.','',
      '| Start | Controller | Outcome | Drops | Help | Time to outcome | Trial |','|---|---|---|---:|---:|---:|---|',*rows,'',
      'Seeds 2071254244 (previous drop) and 2554518947 (previous success) were available during controller development. Seed 4031608169 was chosen before collecting either result. Each run used zero training episodes. Completion time applies only to seated, unaided transfers. A request for help ends a trial.','',
      f"Verified {output['verified_cameras']} of 48 full-length browser recordings. Each includes the original policy camera and seven rendered observer angles. [Paired data](results.json) · [Protocol](protocol.json)"]
if output['pairs']:
    first=output['pairs'][0]
    if 'audit' in first['control']:
        base=first['control']['audit']
        a,b=base['first_geometric_warning'],base['first_any_divider_contact']
        if a and b:
            text+=['','## Where the original insertion went wrong','',
                   f"The baseline first crossed the candidate's clearance threshold at {a['t']:.2f} s. The first sampled divider contact occurred at {b['t']:.2f} s, against the part. At contact, the robot estimated the part was {abs(b['sensor']['part'][1])*1000:.0f} mm off the slot center toward the negative-y divider. The independent physics trace measured {abs(b['actual']['part'][1])*1000:.0f} mm. The middle finger reached the same divider later. These contact reconstructions use saved robot and part positions at 10 Hz. Control used only camera and onboard readings."]
if (p/'D08-insertion-clearance.jpg').exists():
    text.extend(['', '[Compare the measured lateral position and divider contacts](D08-insertion-clearance.jpg)'])
if output['pairs'] and 'same_input_test' in output['pairs'][0]:
    v=output['pairs'][0]['same_input_test'];hold=v['first_hold_on_identical_original_measurements']
    if hold and 'audit' in output['pairs'][0]['control']:
        base=output['pairs'][0]['control']['audit'];first=base['first_any_divider_contact']
        text.extend(['',f"On the failing baseline’s original head-camera and encoder stream, both policies issued identical motor commands through the pre-insertion phase. The clearance policy first requested a hold at {hold['t']:.2f} s, about {first['t']-hold['t']:.2f} s before the first sampled divider contact. At the first insertion tick the modified progress clock trails the original by one control tick (20 ms). The resulting small command difference precedes the first clearance hold. [Identical-input check](2071254244-same-input.json)"])
if output['complete']:
    ct,ca=[sum(int(q[k]['completed']) for q in output['pairs']) for k in ('control','candidate')]
    text[2:2]=[f"The original controller seated {ct}/3 matched orders; the clearance controller seated {ca}/3. These are three starts on one route.",'']
    for pair in output['pairs']:
        for arm in ('control','candidate'):
            r=pair[arm];audit=r['audit']
            if arm=='candidate':
                events=audit['clearance_events']
                text.extend(['',f"On seed {r['seed']}, the candidate entered the clearance hold {sum(e.get('event')=='hold_forward_to_center_part' for e in events)} time(s). The right hand touched the negative-y divider in {audit['hand_divider_frames']} of {audit['insertion_sample_frames']} insertion samples and the part touched it in {audit['part_divider_frames']}."])
checkpoint_scores=[p/('continuation-'+a)/'score.json' for a in ('control','candidate')]
if all(x.exists() for x in checkpoint_scores):
    out=[read(x) for x in checkpoint_scores]
    assert out[0]['initial_state_sha256']==out[1]['initial_state_sha256']
    assert out[0]['source_trajectory_sha256']==out[1]['source_trajectory_sha256']
    assert all(r['max_prefix_delta']==0 for r in out)
    output['matched_continuations']=[{k:v for k,v in r.items() if k!='samples'} for r in out]
    text.extend(['','## Restarting from the same held-part pose','',
                 f"Both controllers replayed {out[0]['replayed_motor_prefix']} archived motor and sensor ticks to the same pre-insertion pose at {out[0]['checkpoint_s']:.2f} s. Each then used new head-camera images, with MuJoCo’s solver warm-start cleared. These diagnostic continuations are excluded from the full-order totals.",''])
    for f,r in zip(checkpoint_scores,out):
        vfile=f.parent/'verification.json'
        verify=read(vfile) if vfile.is_file() else None
        score=r['scores'][0]
        detail=''
        if verify:
            surfaces=verify['final_contact_geoms']
            support='fell to the floor' if surfaces==['floor'] else 'came to rest across the D07 and D08 shelves' if surfaces==['target_cell07_shelf','target_cell08_shelf'] else 'came to rest against '+', '.join(surfaces)
            detail=f" The part {support}, {score['position_error_mm']:.2f} mm from its intended position."
        text.append(f"- {r['arm'].capitalize()} requested help {r['elapsed_since_restore_s']:.2f} s after restart. The independent evaluator credited {int(score['accepted'])} placements.{detail} [Physical score and contact trace]({f.relative_to(p)})")
(p/'README.md').write_text('\n'.join(text)+'\n')
(p/'results.json').write_text(json.dumps(output,indent=2)+'\n')
print(len(output['pairs']),output['verified_cameras'],output['complete'])
