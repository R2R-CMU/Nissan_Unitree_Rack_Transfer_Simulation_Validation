"""Summarize the five fixed B-pillar trials per layout with all failure time charged."""
from collections import Counter
from pathlib import Path
import json
from statistics import median
p=Path(__file__).resolve().parent
read=lambda file:json.loads(file.read_text())
plan=read(p/'protocol.json')
labels={'control':'Raised + face dots','candidate':'Face dots only'}
def height(slot):return ('Top','Middle','Bottom')[(slot-1)//5]
def fleet(items):
    good=[r['elapsed_s'] for r in items if r['completed']]
    failed=sum(r['elapsed_s'] for r in items if not r['completed'])
    total=sum(r['elapsed_s'] for r in items)
    return dict(attempted=len(items),placed=len(good),drops=sum(r['drops'] for r in items),
                interventions=sum(r['interventions'] for r in items),sim_seconds=round(total,3),
                failed_seconds=round(failed,3),useful_seats_per_simulated_hour=round(3600*len(good)/total,3) if total else None,
                successful_cycles_s=good,median_successful_cycle_s=round(median(good),3) if good else None,
                failure_counts=dict(Counter(r['stop'] for r in items if not r['completed'])))
pairs=[]
nmovies=0
nsensor=0
narrival=0
for case in plan['cases']:
    file=p/(str(case['seed'])+'.json')
    if not file.is_file():continue
    pair=read(file);pair['order']=case
    for arm in labels:
        r=pair[arm]
        assert (r['seed'],r['score']['source'],r['score']['destination'])==(case['seed'],case['source'],case['destination'])
        arrival=p/(r['run']+'-arrival.json')
        if arrival.is_file():
            m=read(arrival);assert (m['source'],m['destination'])==(case['source'],case['destination'])
            r['physical_arrival']=m;narrival+=1
        rec=p/(r['run']+'-views.json')
        if rec.is_file():
            m=read(rec)
            assert m['trajectory_sha256']==r['trajectory_sha256'] and set(m['views'])=={'policy-head','wide','robot','source','destination','eye','head','grip'}
            assert all(v['http']==206 and v['near_end_frame_decoded'] and abs(v['duration_s']-r['elapsed_s'])<.07 for v in m['views'].values())
            r['media_receipt']=rec.name;nmovies+=8
        sensor=p/(r['run']+'-sensors.json')
        if sensor.is_file():
            m=read(sensor);assert m['command_error']==0 and m['head_exposures']==r['head_rgb_count'];nsensor+=1
            r['onboard_observations']=m['phases']
    pairs.append(pair)
totals={k:fleet([pair[k] for pair in pairs]) for k in labels}
subgroups={}
for end in ('source','destination'):
    subgroups[end]={}
    for level in ('Top','Middle','Bottom'):
        rows=[pair for pair in pairs if height(pair['order'][end])==level]
        subgroups[end][level]={k:fleet([pair[k] for pair in rows]) for k in labels}
common=[(pair['order']['source'],pair['control']['elapsed_s'],pair['candidate']['elapsed_s']) for pair in pairs if pair['control']['completed'] and pair['candidate']['completed']]
data=dict(complete=len(pairs)==5 and nmovies==80 and nsensor==10 and narrival==10,pairs=pairs,by_layout=totals,
          by_rack_height=subgroups,matched_success_cycle_seconds=common,
          verified_camera_paths=nmovies,expected_camera_paths=80,independent_sensor_audits=nsensor,independent_arrival_audits=narrival)
lines=['# B-pillar transfers at all three rack heights','',
       'The G1 picked upper B-pillar trim from each of its five assigned source cells. Each pair used the original fixed rack poses and the same one head RGB camera, onboard motion sensors, right hand and 13 printed AprilTags across the two racks. The only visual change was removing three colored posts per part from the scene and the corresponding detector template. The four colored face dots and side paint remained.','',
       '| Source → destination | Rows | Layout | Placed | Dropped | Needed help | Time to outcome | Result |','|---|---|---|---:|---:|---:|---:|---|']
states={'released_part_seen_in_requested_pocket':'Seated','source_observation_missing':'Source part not located','lift_unverified_by_camera':'Lift could not be confirmed','orientation_unobserved':'Held orientation could not be confirmed','placement_unverified_by_camera':'Placement could not be confirmed','imu_tilt_limit':'Robot tilt limit','head_localization_lost':'Rack position lost','load_observation_missing':'Grasp could not be confirmed','no_pinch':'Fingers did not establish a pinch','orientation_not_reached':'Part did not reach requested orientation'}
for pair in pairs:
    src=pair['order']['source'];dst=pair['order']['destination']
    for k,lab in labels.items():
        r=pair[k];state=states.get(r['stop'],r['stop'].replace('_',' '))
        link=f"http://100.122.29.80:8770/history?run={r['run']}&camera=policy-head"
        lines.append(f"| S{src:02d} → D{dst:02d} | {height(src)} → {height(dst)} | {lab} | {r['completed']} | {r['drops']} | {r['interventions']} | {r['elapsed_s']:.2f} s | [{state}]({link}) |")
lines+=['','| Layout | Placed / attempted | Drops | Help | All trial time | Time on failures | Seats per simulated hour | Median successful cycle |',
        '|---|---:|---:|---:|---:|---:|---:|---:|']
for k,v in totals.items():
    if not v['attempted']:continue
    cycle=f"{v['median_successful_cycle_s']:.2f} s" if v['median_successful_cycle_s'] is not None else '—'
    lines.append(f"| {labels[k]} | {v['placed']}/{v['attempted']} | {v['drops']} | {v['interventions']} | {v['sim_seconds']:.2f} s | {v['failed_seconds']:.2f} s | {v['useful_seats_per_simulated_hour']:.1f} | {cycle} |")
lines+=['','Seats per simulated hour includes every failed attempt through its terminal event. Reset, operator recovery and replenishment times are excluded. The five independent work orders were cold starts, each with all 15 parts stocked. Zero training episodes were added in these runs. MuJoCo Warp and rendering ran on an RTX 5090. Inference ran on the workstation CPU.','',
        '| Rack row | Source raised / face | Destination raised / face |','|---|---|---|']
for h in ('Top','Middle','Bottom'):
    cell=[]
    for end in ('source','destination'):
        val=subgroups[end][h]
        cell.append(' / '.join(f"{val[k]['placed']} of {val[k]['attempted']}" for k in labels))
    lines.append(f'| {h} | {cell[0]} | {cell[1]} |')
if len(pairs)==5 and narrival==10:
    supported={arm:sum(pair[arm]['physical_arrival']['first_assigned_support_contact'] is not None for pair in pairs) for arm in labels}
    lines+=['',f"At 10 Hz, the independent physics trace saw the requested part contact a support in its assigned pocket on {supported['control']}/5 raised-cue trials and {supported['candidate']}/5 face-only trials. Contact alone does not count as a placement. [Per-order distances, support contacts and control phases](results.json)"]
if len(pairs)==5 and nsensor==10 and narrival==10:
    by_source={row['order']['source']:row for row in pairs}
    row=by_source[2]['candidate']; ap=row['physical_arrival']['closest_while_opposed_after_pickup']
    exposure=row['onboard_observations']['insert']
    bottom=[by_source[14][k]['onboard_observations']['walk_to_source'] for k in labels]
    lines+=['','**Where the failures happened.** During face-only D02 insertion, the robot accepted a rack position update on '
            f"{exposure['accepted_rack_pose_updates']} of {exposure['head_exposures']} actual head-camera exposures. The gripped part came within {ap['distance_m']*1000:.0f} mm of the target, including {abs(ap['rack_xyz_offset_mm'][0]):.0f} mm left to travel into the rack. It never touched its assigned support at the sample instants.",
            '',f"At bottom cell S14 both controllers saw the rack ({bottom[0]['accepted_rack_pose_updates']}/{bottom[0]['head_exposures']} and {bottom[1]['accepted_rack_pose_updates']}/{bottom[1]['head_exposures']} exposures), yet neither measured the part before pickup. S11 failed at the grasp or while verifying a load. These trials test different failure points from the high shelf at D02."]
if (p/'B-pillar-orders.jpg').is_file():
    lines+=['','[Compare elapsed time and physical outcomes across the five starts](B-pillar-orders.jpg)']
if common:
    lines+=['','On the starts where both methods seated the part, the cycle times (raised / face only) were '+', '.join(f'S{src:02d} {a:.2f} / {b:.2f} s' for src,a,b in common)+'.']
lines+=['',f'Full-length browser recordings verified for {nmovies}/80 views. For each order the original head camera and seven simulated observer views cover the terminal event. Independent sensor replays checked {nsensor}/10 complete jobs. [Protocol](protocol.json) · [Physical scores, terminal camera durations and sensor evidence](results.json)']
if len(pairs)==5:
    a,b=totals.values()
    lines[2:2]=[f"The face-only layout seated {b['placed']} of five full orders. The raised layout seated {a['placed']}. Both were tested on the same five varied starts, spanning all assigned upper B-pillar cells. Results on the single middle route used in earlier development are reported separately.",'']
(p/'README.md').write_text('\n'.join(lines)+'\n')
(p/'results.json').write_text(json.dumps(data,indent=2)+'\n')
print('pairs',len(pairs),'cameras',nmovies,'sensor audits',nsensor,'complete',data['complete'])
