"""Create the study note only after the independent sensors, replays and station media have passed."""
from pathlib import Path
import json

study=Path(__file__).parent
rows=json.loads((study/'physical-results.json').read_text());sight=json.loads((study/'wrist-serial-sightings.json').read_text())
conditions={'head_only':'Head only, bare wrist','wrist_disabled':'Head only, camera mounted','wrist_enabled':'Head and wrist, camera mounted'}
stops={'no_pinch':'Could not pinch the part','source_withdrawal_view_lost':'Lost the view at pickup','source_withdrawal_incomplete':'Could not withdraw the part','placement_unverified_by_camera':'Placement could not be verified','released_part_seen_in_requested_pocket':'Placed unaided'}
archived=json.loads((study/'reused-control-movies.json').read_text());assert len(archived)==3
for r in rows:
    f=archived[r['run']] if r['condition']=='head_only' else json.loads((study/(r['run']+'-films.json')).read_text())
    assert f['range_status']==206 and len(f['observer']['sha256'])==7
    assert set(f['source'])=={'policy-'+k for k in r['optics']}
lines=['# Does a wrist camera help the G1 place parts?', '',
'Across three matched starts, the G1 completed one transfer with each camera setup. The clearest benefit of the wrist camera was at S14. It helped the right hand lift the B-pillar trim and carry it to the destination. The part dropped during placement. At S08 the robot finished with either setup. At S03 the hatch controller could see the wrist feed but its specialized pickup code only uses the head feed.', '',
'## Three sensor conditions', '',
'Every run used the same 94 printed tags, stock rack, physical parts, starting configuration and controller settings. The robot used its encoders and IMU in all conditions. We reused the existing head-only orders. We then tested a camera on the right wrist and separately ran the same mounted G1 with wrist acquisition disabled. The latter two had identical compiled contact geometry, mass, inertia, camera calibration and motor schedules. The casing and bracket add two contact shapes. Although their geometry declares 12 g and 3 g, MuJoCo’s explicit wrist-link mass stays at 0.457415 kg. Model the added wrist inertia before a physical deployment.', '',
'| Configuration | Unaided transfers | Dropped parts | Required help | Successful cycle |', '|---|---:|---:|---:|---:|']
for k,label in conditions.items():
    a=[r for r in rows if r['condition']==k];cycles=[r['success_cycle_s'] for r in a if r['complete']];assert len(cycles)==1
    lines.append(f"| {label} | {sum(r['complete'] for r in a)}/{len(a)} | {sum(r['drops'] for r in a)}/{len(a)} | {sum(r['interventions'] for r in a)}/{len(a)} | {cycles[0]:.3f} s |")
lines += ['', 'The RTX 5090 ran MuJoCo Warp and rendered the sensors. The Core i9-14900K ran the policy and vision. These orders used zero new human-video, teleoperation or simulation training episodes. Across the three two-camera runs, the 95th percentile of policy update time ranged from 8.91 to 17.00 ms. The comparison did not benchmark Jetson. Each condition has one success, all at D08, so these times do not establish a speed advantage or general reliability.', '',
'## Individual orders and recordings', '',
'| Source → destination | Configuration | Result | Drops | Time to outcome | Recorded views |', '|---|---|---|---:|---:|---|']
for r in rows:
    s,t=r['slots'];base='http://100.122.29.80:8770/history?run='+r['run']+'&camera='
    views=f'[Head]({base}policy-head) · [Right hand]({base}grip)'+(f' · [Wrist sensor]({base}policy-wrist)' if r['condition']=='wrist_enabled' else '')
    lines.append(f"| S{s:02d} → D{t:02d} | {conditions[r['condition']]} | {stops[r['stop']]} | {r['drops']} | {r['sim_seconds']:.3f} s | {views} |")
lines+=['', '## What the wrist camera contributed', '',
'We first replayed every real sensor stream from the simulated G1 in a world containing the robot alone. That reproduced every logged motor command. We then replayed the same two-camera bus with only the wrist frames withheld, keeping the measured head images, joints and IMU identical. Once a command differs on this replay, the saved physical trajectory cannot predict what would happen under the alternative command.', '',
'| Order | Wrist frames | Frames decoding the requested serial | Part poses accepted from wrist | First changed motor command with wrist hidden |', '|---|---:|---:|---:|---|']
for r in rows:
    if r['condition']!='wrist_enabled':continue
    f=sight[r['run']];e=r['wrist_masked_replay']['first_difference'];act=(f"{e['time_s']:.3f} s, right elbow, {e['command_delta_rad']*180/3.14159265359:.2f}°" if e else 'None over the recorded trial')
    lines.append(f"| S{r['slots'][0]:02d} | {f['camera_frames']} | {f['decoded_frame_count']} | {r['part_pose_counts'].get('wrist_part',0)} | {act} |")
lines+=['', '![Two synchronized head and wrist camera exposures during pickup](matched-sensor-images.png)', '', 'At S14, the mounted head-only run lifted the part 10 mm and stopped without a pinch. The wrist-enabled run lifted it 277 mm. At S08, the eight accepted wrist pose estimates left the recorded commands unchanged when withheld on the same sensor trajectory. At S03, 61 wrist images contained a readable serial. The top-row hatch alignment and withdrawal code reads the head view. The wrist produced no accepted part poses in that run. The equal-mount head-only run nevertheless reached the destination before dropping the hatch. The independently simulated repetitions show small sensor and command differences before the first wrist exposure, so differences between their outcomes cannot be assigned to camera input alone.', '',
'The wrist captured RGB and registered depth on demand during manipulation. Its 25 fps station recording holds its last genuine exposure between acquisitions. All 75 recordings cover their original trials and can be viewed on the station. [Archived control views](reused-control-movies.json)', '',
'## Could the wrist measure the hatch pose?', '',
'In a separate offline check, we estimated the hatch pose from the wrist images and registered depth alone, using the known printed label dimensions. We saved all estimates before loading the physics state to score them. Of 118 wrist images, 61 yielded an estimate. Among those 61, median error was 0.48 mm and 0.98°. The 95th percentile was 1.33 mm and 2.03°. Only six estimates came during withdrawal, and the last arrived at 12.68 s, roughly 4.64 s before the robot stopped. The gaps in coverage and the accuracy of real depth measurements still matter. This estimator has only been tested on recorded simulation images. [Per-image estimates and coverage](s03-wrist-camera-errors.json)', '',
'[Protocol](protocol.json) · [Identical-mount control](mount-control.json) · [Physical scores and exact sensor replay](physical-results.json) · [Same-start timing](paired-clocks.json) · [Independent serial decoding](wrist-serial-sightings.json)']
(study/'README.md').write_text('\n'.join(lines)+'\n')
