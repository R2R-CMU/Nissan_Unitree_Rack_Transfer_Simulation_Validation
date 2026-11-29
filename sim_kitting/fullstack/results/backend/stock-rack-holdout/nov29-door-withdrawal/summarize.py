"""Produce a reviewable record from the complete physical and sensor receipts."""
import json,statistics
from pathlib import Path

study=Path(__file__).resolve().parent
results=json.loads((study/'results.json').read_text())
out=['# Back-door trim withdrawal on the original stock rack','',
     'We ran one top-row transfer (S04 to D05) and one middle-row transfer (S07 to D07). The comparison uses the exact starting pose and part orientation of each previous full-source order. Both tasks had failed before, so the two cases are useful for debugging and cannot estimate fleet reliability.',
     '',
     'The experimental controller keeps the hand closed and backs straight out along the source pocket. It requests a turn only when two G1 head images, 35–350 ms apart, agree on the part pose in the hand and put the rear edge at least 15 mm outside the rack. The part outline comes from the proxy drawing. The two-frame test also checks finger encoders. MuJoCo part position and contact data are available only to the independent scorer.',
     '', '## Full orders', '',
     '| Route | Controller | Placement | Drops | Help | Time to stop | Outcome |',
     '|---|---|---:|---:|---:|---:|---|']
for case in results:
    for key,label in (('control','Prior depth-enabled'),('candidate','Straight withdrawal')):
        r=case[key];s=r['score']
        url=f"http://100.122.29.80:8770/history?run={r['run']}&camera=policy-head"
        out.append(f"| S{case['source']:02d} → D{case['destination']:02d} | [{label}]({url}) | {int(s['accepted'])} | {int(s['drop'])} | {int(s['operator_intervention'])} | {r['time_s']:.3f} s | {s['stop'].replace('_',' ')} |")
out+=['', 'The time column includes failed attempts. Successful cycle time requires an independently accepted placement. The control and candidate use the same fixture, cameras, joint actuators, locomotion model and initial physical state. Small GPU contact differences may accumulate even with an identical initial state.', '']
for case in results:
    r=case['candidate']; confirmations=[x for x in r['events'] if x.get('event')=='door_source_edge']
    took=any(x.get('event')=='straighten_before_leaving_source' for x in r['events'])
    msg='began the extra withdrawal' if took else 'stopped before the extra withdrawal'
    carry=r['first_carry'];physical=f" The scored rear edge was {carry['rear_clearance_mm']:.2f} mm clear when the robot started to carry." if carry else ''
    gap=f" The maximum observed rear-edge clearance was {max(v['clearance_mm'] for v in confirmations):.2f} mm." if confirmations else ''
    detail=(f"During withdrawal the head camera supplied {len(confirmations)} usable part poses."
            if took else "This order did not exercise the new clearance check.")
    out+= [f"The G1 {msg} on S{case['source']:02d}. {detail}{gap}{physical}",'']
carry=json.loads((study/'carry-contact-evidence.json').read_text())
first=carry['source_contacts_before_floor'][0]; last=carry['last_opposed_before_floor']; floor=carry['first_floor']
out+=['## What caused the middle-row drop','',
      f"The trim cleared the source opening at {carry['first']['t']:.3f} s. While turning toward the assembly rack, it hit the source rack again at {first['t']:.3f} s ({', '.join(first['source_contacts'])}). At the last opposed grasp, {last['t']:.3f} s, the G1 had turned {last['pelvis_heading_deg']:.1f}° and the trim was touching {', '.join(last['source_contacts'])}. The first floor contact was at {floor['t']:.3f} s. The source-clearance check verified a straight exit. This run shows that the planned turn also needs room for the full width of the part. [Contact timeline](carry-contact-evidence.json)",'']
envelope=json.loads((study/'swept-clearance-head.json').read_text())['samples'][-1]
out+= [f"On its last source image the G1 measured {envelope['pelvis_to_rack_mm']:.1f} mm from the pelvis to the rack and a {envelope['furthest_corner_radius_mm']:.1f} mm radius from the pelvis to the farthest part corner. Even an in-place turn with an unchanged grasp would have had only {envelope['clearance_full_yaw_at_fixed_base_mm']:.1f} mm of clearance. A turn while walking has to account for the pelvis path and the arm motion too. [Head-only measurement and replay](swept-clearance-head.json)", '']
out+=['## Restored source grasps', '',
      'The following pairs replay the original stock motor commands up to 0.16 s before its first withdrawal decision. Each continuation starts from the same saved joint positions, velocities and controls. The solver warm start is omitted for both branches. Each stops at first carry, an operator intervention or 10 seconds. Negative clearance means the part still extends inside the source rack. These short continuations are excluded from every full-order KPI.',
      '', '| Source | Branch | Prefix motor commands | Terminal phase | Physical rear-edge clearance | Part still on rack | Opposed finger contact |','|---|---|---:|---|---:|---|---|']
for case in results:
    pair=[json.loads((study/f"restore-s{case['source']:02d}-{key}.json").read_text()) for key in ('control','candidate')]
    assert pair[0]['initial_sha256']==pair[1]['initial_sha256'] and pair[0]['identical_prefix_ticks']==pair[1]['identical_prefix_ticks']
    for r,label in zip(pair,('Prior depth-enabled','Straight withdrawal')):
        last=r['last']
        out.append(f"| S{case['source']:02d} | {label} | {r['identical_prefix_ticks']:,} | {r['terminal'].replace('_',' ')} | {last['rear_clearance_mm']:.2f} mm | {'yes' if last['source_contacts'] else 'no'} | {'yes' if last['opposed'] else 'no'} |")
out+=['','## Camera and command checks','']
for case in results:
    r=case['candidate'];rep=r['replay']; rec=r['views']
    assert len(rec)==8 and all(v['http']==206 and v['near_end_frame_decoded'] for v in rec.values())
    hd=rep['dark_camera_replay'];assert hd['tag_fixes']==0
    out.append(f"- S{case['source']:02d} reproduced all {rep['ticks']:,} motor commands from {rep['checked_exposures']} recorded head exposures plus the joint and inertial sensors. All eight full recordings of that same physics trajectory passed an HTTP playback and end-frame decode check. [Camera checks]({r['run']}-views.json)")
out+=['','The observer cameras play the measured physics trajectory. Only the head camera supplied images to the controller. The CPU executed perception and the task program, and the 5090 ran MuJoCo Warp. All frozen controllers used zero new training episodes. [Protocol](protocol.json) · [Per-case scores](results.json) · [Matched continuation protocol](restore-protocol.json) · [Controller changes](candidate.patch)']
(study/'README.md').write_text('\n'.join(out)+'\n')
