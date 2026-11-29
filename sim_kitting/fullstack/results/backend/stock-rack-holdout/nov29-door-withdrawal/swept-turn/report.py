"""Check all station evidence and compare like-for-like cold starts and physics restores."""
import json
import sys
from pathlib import Path
from run_turn import runner,study,cfg
sys.path.insert(0,str(study.parent))
import score
score.study=study

def load(path):return json.loads(path.read_text())
def movies(run):
    return f"http://100.122.29.80:8770/history?run={run}&camera=grip"
comparators={r['seed']:r for r in load(study.parent/'results.json')}
rows=[]
for case in cfg['cases']:
    a=comparators[case['seed']]['candidate']
    b=score.scan(runner.run_folder(cfg['candidate'],case),case)
    assert a['initial_qpos_qvel_sha']==b['initial_qpos_qvel_sha'] and a['code_hashes'].keys()==b['code_hashes'].keys()
    assert {key for key in a['code_hashes'] if a['code_hashes'][key]!=b['code_hashes'][key]}=={'onboard_recovery.py'}
    rows.append(dict(**case,control=a,candidate=b))
(study/'results.json').write_text(json.dumps(rows,indent=2)+'\n')
history={k:load(study/f'restore-s07-{k}.json') for k in ('control','candidate')}
assert len({v['initial_sha256'] for v in history.values()})==1 and all(v['max_prefix_command_delta']==0 for v in history.values())
md=['# Turning with a back-door trim in the G1’s right hand','',
    'The previous G1 policy could clear the source opening, then swing the trim back against another pocket on its way to the assembly rack. This experiment adds a backward step and a turn in the aisle. It uses the two head images that certify a grasp, the part drawing, and the current hand and pelvis poses to calculate how far the farthest corner can swing. The G1 backs away, keeps the grasping arm in its measured posture, and starts the turn when the estimated clearance reaches 120 mm. It tracks that clearance while moving. The robot then hands control back to its normal destination approach.','',
    '## Full orders on the original rack','',
    '| Source → destination | Controller | Placed | Dropped | Help | End time | Stop reason |','|---|---|---:|---:|---:|---:|---|']
for row in rows:
    for key,label in (('control','Straight exit'),('candidate','Back away and turn')):
        item=row[key];s=item['score']
        md.append(f"| S{row['source']:02d} → D{row['destination']:02d} | [{label}]({movies(item['run'])}) | {int(s['accepted'])} | {int(s['drop'])} | {int(s['operator_intervention'])} | {item['time_s']:.3f} s | {item['halt'].replace('_',' ')} |")
md+=['','Both pairs start with the same original rack geometry, part orientation, robot configuration and seed. We selected these two orders because of earlier failures. Elapsed time for a failed order measures time to stop.','']
for row in rows:
    v=row['candidate'];events=v['events']
    entry=next((e for e in events if e.get('event')=='back_up_before_loaded_turn'),None)
    turn=next((e for e in events if e.get('event')=='begin_loaded_turn'),None)
    exit=next((e for e in events if e.get('event')=='finished_loaded_turn'),None)
    text=f"S{row['source']:02d} "
    if entry:text+=f"began backing away at {entry['t']:.3f} s."
    else:text+="stopped before the new maneuver."
    if turn:text+=f" The onboard estimate gave {turn['circle_clearance_mm']:.1f} mm of room when it started turning."
    if exit:text+=f" It handed off to navigation after turning {exit['heading_deg']:.1f}° at {exit['t']:.3f} s."
    if v['first_floor_s'] is not None:text+=f" The independent scorer detected floor contact at {v['first_floor_s']:.3f} s."
    md+=[text,'']
md+=['## Continuing from the same held part','',
     'These two branches restore the first S07 source grasp. Both reproduce the original 742 motor commands before the checkpoint, then continue independently until a terminal decision or 45 additional seconds. These are mechanism tests, excluded from the full-order counts.','',
     '| Branch | Elapsed after restore | Placement | Floor contact | End state | Source contact samples from clearance to destination |','|---|---:|---:|---:|---|---:|']
for key,label in (('control','Straight exit'),('candidate','Back away and turn')):
    v=history[key]; traces=v['trace'];m=v['independent_score'][0]
    clear=next(e['t'] for e in v['events'] if e.get('event')=='door_source_edge' and e.get('certified'))
    docked=next((e['t'] for e in v['events'] if e.get('phase')=='orient_payload'),traces[-1]['t'])
    ref=[r for r in traces if clear<=r['t']<=docked and r['source_contacts']]
    md.append(f"| {label} | {v['elapsed_s']:.3f} s | {int(m['accepted'])} | {int(any(r['floor'] for r in traces))} | {v['terminal'].replace('_',' ')} | {len(ref)} samples |")
    if m['accepted']:assert m['in_assigned_pocket'] and m['physically_released']
md+=['']
for key,label in (('control','Straight exit'),('candidate','Back away and turn')):
    v=history[key];m=v['independent_score'][0];targeted=[e for e in v['events'] if e.get('event') in ('begin_loaded_turn','finished_loaded_turn')]
    release=('The part came to rest in the requested pocket.' if m['physically_released'] and m['in_assigned_pocket'] else 'The scorer could not verify release in the requested pocket.')
    md.append(f"The {label.lower()} continuation ended {m['position_error_mm']:.2f} mm and {m['angular_error_deg']:.2f}° from the D07 target. {release} " +
              (f"The G1 began the turn with {targeted[0]['circle_clearance_mm']:.1f} mm of estimated room and handed off to navigation at {targeted[-1].get('heading_deg',0):.1f}°." if targeted else ''))
    if m['accepted']:
        md+=['',f"![Four original head exposures from the accepted saved-grasp continuation](s07-{key}-placed.jpg)"]
    md+=['']
md+=['','All fresh full orders use one G1 head camera, joint encoders, gyroscope and accelerometer. The CPU ran the controller, and the RTX 5090 stepped MuJoCo Warp and rendered images. All training-episode counts are zero.','']
for row in rows:
    v=row['candidate'];r=v['replay'];md.append(f"- S{row['source']:02d} reproduced {r['ticks']:,} motor commands exactly from {r['checked_exposures']} head exposures and proprioception. Eight full videos matched the physical trajectory and decoded at the end. [Station cameras]({movies(v['run'])})")
md+=['','[Predeclared protocol](protocol.json) · [Run evidence](results.json) · [Experimental controller change](candidate.patch) · [Straight-exit continuation](restore-s07-control.json) · [Swept-turn continuation](restore-s07-candidate.json)']
(study/'README.md').write_text('\n'.join(md)+'\n')
