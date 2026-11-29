"""Summarize the two physical starts after their scoring, sensor replay and film verification."""
from pathlib import Path
import json, collections
study=Path(__file__).parent;read=lambda f:json.loads(f.read_text());p=read(study/'protocol.json');ordered=[r for seed in p['seeds'] for r in read(study/f'S03-{seed}.json')]
lines=['# Can wrist feedback keep the upper hatch trim in the G1’s grasp?', '',
'Both controllers started at the source rack with the same mounted right-wrist RGB-D camera, head RGB-D camera, encoders, IMU, original physical rack and 94 printed tags. The new control uses wrist depth and the requested part’s serial to center the hand on the pickup boss while the head loses sight of it. It also checks the visible part for movement relative to the palm and can use static rack marks from the wrist during withdrawal.', '',
'| Start | Controller | Outcome | Dropped | Needed help | Time to outcome | Max lift | Recording |', '|---|---|---|---:|---:|---:|---:|---|']
for r in ordered:
 f=read(study/(r['run']+'-films.json'));assert f['range_status']==206 and len(f['observer']['sha256'])==7 and set(f['source'])=={'policy-head','policy-wrist'}
 assert sum(v['unique_'+k.split('-')[1]+'_exposures'] for k,v in f['source'].items())==r['matched_replay']['checked_exposures']
 label='Original' if r['condition']=='control' else 'Wrist-guided hatch pickup';seed='Earlier start' if r['seed']==p['seeds'][0] else 'Fresh start'
 base='http://100.122.29.80:8770/history?run='+r['run']+'&camera=';stop=r['stop'].replace('_',' ')
 lines.append(f"| {seed} | {label} | {stop} | {r['drops']} | {r['interventions']} | {r['sim_seconds']:.3f} s | {r['scores']['lift_m']*1000:.1f} mm | [Wrist]({base}policy-wrist) · [Head]({base}policy-head) · [Grasp]({base}grip) |")
lines+=['','## Did the wrist measurements change what the robot did?', '',
'For each candidate we replayed the measured robot bus in an empty, robot-only calibration model. The full candidate reproduced every recorded motor command. A second controller received the exact same head and wrist pixels and all the same measured joint and IMU samples, but used the original hatch pickup logic. This isolates what the new wrist feedback contributed. A replay on a fixed trace does not predict how an alternative command would change the physical trajectory.', '',
'| Candidate start | Wrist pickup-center fixes | Wrist rack fixes | Palm-relative load checks | First change in motor command |', '|---|---:|---:|---:|---|']
for r in ordered:
 if r['condition']!='candidate':continue
 h=r['readings'];diff=r['wrist_fallback_replay']['first_change'];changes=f"{diff['time_s']:.3f} s, {diff['joint'].removesuffix('_joint').replace('_',' ')}, {diff['delta_rad']*180/3.14159265359:.2f}°" if diff else 'None'; lines.append(f"| {r['seed']} | {h.get('wrist_centered_pickup',0)} | {h.get('wrist_rack_fix',0)} | {h.get('wrist_load_offset_mm',0)} | {changes} |")
lines+=['','## Physical contact', '', 'Contacts below were reconstructed only for scoring at 50 Hz from the stored physical trajectories. Opposing contact means the right thumb touched the hatch at the same sample as the index or middle finger. The controller had no access to these labels.', '']
for r in ordered:
 c=r['scorer_contacts'];intervals=c['intervals'].get('opposed_fingers',[]);phase=c['phase_contact_sample_counts'];by_phase=', '.join(f'{k} {v["opposed_fingers"]}' for k,v in phase.items() if v.get('opposed_fingers')) or 'none';ended=intervals[-1][1] if intervals else None
 label='original control' if r['condition']=='control' else 'wrist feedback';suf=f' Last opposing contact was at {ended:.2f} s.' if ended is not None else ''
 fixture_info=[]
 for name in ('source_cart','target_cart','floor'):
  windows=c['intervals'].get(name,[])
  if windows:fixture_info.append(f'{name.replace("_cart", " rack")} through {windows[-1][1]:.2f} s')
 lines.append(f"- **{r['seed']}, {label}.** Samples with opposing finger contact by phase — {by_phase}.{suf} Recorded fixture contact — {', '.join(fixture_info) or 'none'}.")
lines+=['', 'On the earlier start the hand withdrew 277 mm and the camera confirmed the load at 15.74 s. The requested wrist roll jumped 2.23 rad on the next 20 ms control update. Opposing contact ended at 15.80 s, all hand contact ended at 15.84 s, and the hatch hit the floor at 16.18 s. The eventual localization alarm followed the loss. On the fresh start, the thumb and an opposing finger touched the hatch together for just one sampled instant. The part fell at the source. Both failure modes matter before treating an improved pickup as a complete transfer.', '', '## Nissan measures', '']
for key in ('control','candidate'):
 rr=[r for r in ordered if r['condition']==key];cy=[r['scores']['cycle_seconds'] for r in rr if r['completed']];cyc=', '.join(f'{i:.3f} s' for i in cy) or 'unavailable';label='Original control' if key=='control' else 'Wrist feedback';p95=[r['hardware']['policy_update_ms']['p95'] for r in rr]
 lines.append(f"- **{label}.** {sum(r['completed'] for r in rr)}/2 completed unaided, {sum(r['drops'] for r in rr)}/2 dropped, {sum(r['interventions'] for r in rr)}/2 needed help. Successful cycle time was {cyc}. The 95th percentile control update took {min(p95):.2f}–{max(p95):.2f} ms across the two runs.")
lines+=['','All four orders used zero new human-video, teleoperation or simulation training episodes. The RTX 5090 ran physics and camera rendering. The i9-14900K ran vision and control. No Jetson measurement was made. One earlier failure and one previously untested start form this two-case engineering check.', '', '[Protocol](protocol.json) · [Earlier start](S03-'+str(p['seeds'][0])+'.json) · [Fresh start](S03-'+str(p['seeds'][1])+'.json)']
lines+=['', '[Follow-up test of the wrist command during carry](handoff.md)']
(study/'README.md').write_text('\n'.join(lines)+'\n')
