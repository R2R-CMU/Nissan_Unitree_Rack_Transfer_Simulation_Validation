"""Combine the four cryptographically paired physical orders and all cameras."""
from pathlib import Path
from statistics import mean
import json
import sys
import importlib.util
p=Path(__file__).resolve().parent
loader=importlib.util.spec_from_file_location('withdrawal_metrics',p.parent/'report.py')
stats=importlib.util.module_from_spec(loader);loader.loader.exec_module(stats)
read=lambda f:json.loads(f.read_text())
def main():
    cfg=read(p/'protocol.json');rows=[];replays=[];expected=[];books=0
    for c in cfg['cases']:
        file=p/f"pair-{c['seed']}.json"
        pair=read(file) if file.exists() else None
        if pair:
            assert pair['control']['initial_state_hash']==pair['candidate']['initial_state_hash']
            replays.extend(pair['intervention_replays']);books+=1
        for arm in ('control','candidate'):
            name=f"{cfg[arm]}-{c['seed']}-head-rgb-s12"; expected.append(name)
            path=p/(name+'-clearance.json')
            if not path.exists():continue
            d=stats.measure(read(path)); assert d['source']==12
            f=p/(name+'-views.json');views=read(f)['views'] if f.exists() else {}
            if views:assert len(views)==8 and all(v['http']==206 and v['near_end_frame_decoded'] for v in views.values()) and read(f)['trajectory_sha256']==d['trajectory_hash']
            rec=pair[arm] if pair else {}
            raw=read(path)['frames']
            q=next((i for i in range(len(raw)-1,-1,-1) if raw[i]['opposed']),-1)
            shelf='source_cell12_shelf'; roof='source_cell07_shelf'
            d.update(seed=c['seed'],start=c['kind'],arm=arm,views=views,seated=rec.get('completed'),help=rec.get('interventions'),
                     scored_placement_error_mm=rec.get('score',{}).get('position_error_mm'),
                     source_shelf_contact_ticks_while_held=sum(shelf in v['source_contacts_x_from_lip_mm'] and v['opposed'] for v in raw),
                     source_shelf_contacts_before_last_pinch=sum(shelf in v['source_contacts_x_from_lip_mm'] for v in raw[:q+1]),
                     upper_part_ticks_before_last_pinch=sum(roof in v['source_contacts_x_from_lip_mm'] for v in raw[:q+1]),
                     upper_hand_ticks_before_last_pinch=sum(roof in v['hand_rack_contact'] for v in raw[:q+1]),
                     replay_ticks=rec.get('replay',{}).get('ticks'),camera_frames=rec.get('head_rgb_count'),new_training_episodes=rec.get('training'),
                     terminal_views=f.name if views else None,independent_trace=path.name)
            if rec:
                assert rec['trajectory_sha256']==d['trajectory_hash'] and rec['drops']==int(d['drop']) and abs(rec['elapsed_s']-d['duration'])<.01
            rows.append(d)
    count=sum(len(r['views']) for r in rows)
    complete=len(rows)==4 and books==2 and count==32
    data={'complete':complete,'expected_orders':expected,'completed_orders':len(rows),'paired_replay_books':books,'verified_views':count,
          'verified_replay_ticks':sum(r['replay_ticks'] or 0 for r in rows),'verified_head_exposures':sum(r['camera_frames'] or 0 for r in rows),
          'orders':rows,'controller_intervention_replays':replays}
    (p/'results.json').write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    if len(rows)<4:return
    text=['# A 10 mm rise during withdrawal from S12','',
          'On the new start, the G1 kept the hatch between its fingers until it was completely out of the source rack. It then lost its position while carrying the part and dropped it. On the repeated start, raising the hand stopped the shelf scrape but put the hand and hatch into the shelf above. Neither controller seated a hatch. Keep the original lower-row motion pending a better clearance check.','',
          '| Start | Controller | Pinch at shelf exit | Pinch at end of pull | Part touched overhead | Hand touched overhead | Dropped | Help | Elapsed |',
          '|---|---|---|---|---|---|---|---|---:|']
    for r in rows:
        title='Original' if r['arm']=='control' else '+10 mm'
        yn=lambda b:'yes' if b else 'no'
        link=f"http://100.122.29.80:8770/history?run={r['run']}&camera=grip"
        text.append(f"| {r['seed']} | [{title}]({link}) | {yn(r['held_at_first_exit'])} | {yn(r['still_held_at_end'])} | {yn(r['upper_part_contacts'])} | {yn(r['upper_hand_contacts'])} | {yn(r['drop'])} | {yn(r['help']) if r['help'] is not None else 'pending'} | {r['duration']:.3f} s |")
    text+=['','On the repeated start (1455550702), the original hatch struck the front edge with the last stable pinch 129 mm inside the opening. Adding 10 mm increased the minimum gap beneath the hatch from −3.8 to +4.3 mm up to the last pinch. The hatch still extended 201 mm inside when the pinch failed. The hand touched the upper shelf in 41 of 166 withdrawal samples, and the part touched it twice. The original hand touched it twice, after its last opposed grip.','',
           'On the prospective start (3441150543), the original let go while the hatch still extended 80 mm inside. The higher pull cleared the part and finished withdrawal with 77 mm to spare beyond the front edge. Neither the hand nor the hatch touched the shelf above during this pull. The order later stopped after losing head-camera localization.','',
           '## Nissan measures','',
           '| Two matched starts | Unassisted placements | Dropped parts | Jobs needing help | Total simulated time | Successful cycle time |',
           '|---|---:|---:|---:|---:|---|']
    for arm,label in [('control','Original'),('candidate','+10 mm')]:
        v=[r for r in rows if r['arm']==arm]
        text.append(f"| {label} | {sum(int(r['seated'] or 0) for r in v)}/2 | {sum(int(r['drop']) for r in v)}/2 | {sum(int(r['help'] or 0) for r in v)}/2 | {sum(r['duration'] for r in v):.3f} s | No completed placements |")
    text+=['','Both trials used one head RGB camera, IMU and encoders. The 49 physical rack signs, part geometry, SONIC gait, manipulator, locations and initial states were paired. New training episodes were zero. Vision and policy ran on the station CPU. The RTX 5090 ran simulation and rendering. The controller used only the original robot sensor inputs, part family and nominal row from its work order.','',
           'The offset was limited to the bottom-row hatch extraction, ramped in over 0.24 s and reached 10 mm. Sensor-only command replay checked the outcome of every motor packet. Rerunning the modified program on each baseline sensor recording established when the arm command first changed. Geometric clearances and contact forces were unavailable to control. Small negative distances reflect compliant collision. All four were uninterrupted full-source orders with randomized poses; fresh GPU trajectories can diverge even with the same initial state.','',
           f"{data['verified_replay_ticks']:,} controller packets reproduced; {data['verified_head_exposures']:,} original head images and {count}/32 end-to-end camera recordings verified.",'',
           '[Full results and camera hashes](results.json) · [Frozen test design](protocol.json) · [Controller change](candidate.patch) · [Earlier source-cell diagnosis](../README.md)']
    (p/'README.md').write_text('\n'.join(text)+'\n')
    print('cases',len(rows),'pairs',books,'views',count,'complete',complete)
if __name__=='__main__':main()
