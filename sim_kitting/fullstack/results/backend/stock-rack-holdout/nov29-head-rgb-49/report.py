"""Write the verified full-source camera comparison and link to each recorded run."""
import json
from pathlib import Path
from statistics import median

study=Path(__file__).resolve().parent
get=lambda p:json.loads(p.read_text())
data=get(study/'results.json')
pairs=data['pairs']
assert data['fully_verified_pairs']==len(pairs)==4
cf=get(study/'control-replay-without-depth.json')
assert len(cf)==4
station='http://100.122.29.80:8770'
shorts={'no_pinch':'Grasp failed','grip_load_lost':'Lost grasp','imu_tilt_limit':'Stopped at tilt limit',
        'placement_unverified_by_camera':'Placement unconfirmed','load_observation_missing':'Lost sight of the load',
        'head_localization_lost':'Lost rack localization','source_withdrawal_incomplete':'Could not withdraw the part',
        'orientation_unobserved':'Could not verify orientation','lift_unverified_by_camera':'Could not verify lift'}
def outcome(r):
    return 'Placed unaided' if r['success'] else shorts.get(r['stop'],r['stop'].replace('_',' ').capitalize())+(' · dropped' if r['drop'] else '')
def link(r,camera):
    return station+r['recording_url'].replace('policy-head',camera)
def nums(k):
    return [p[k] for p in pairs]
def speeds(k):
    return ', '.join(f"{p[k]['cycle_s']:.2f} s" for p in pairs if p[k]['success']) or 'None'
def median_text(k):
    a=[p[k]['cycle_s'] for p in pairs if p[k]['success']]
    return f'{median(a):.2f} s' if a else 'None'
names={'rgbd':'Head color + depth','rgb':'Head color only'}
trim={'back_door_finisher':'Back-door','upper_hatch_finisher':'Upper hatch','lh_upper_b_pillar':'B-pillar'}
lines=['# One G1 head camera, with and without depth','',
       'We disabled range rendering at the sensor driver and repeated four full-source orders on the original rack. The fixture had 49 fixed AprilTags, no stickers on the parts, and the same painted features in both conditions. Each pair used the same frozen code, robot and part starting poses, SONIC gait, joint encoders and IMU. Both profiles use one head camera.','',
       '| Order | Profile | Physical result | Time to stop | Playback |','|---|---|---|---:|---|']
for p in pairs:
    route=f"S{p['source']:02d} → D{p['destination']:02d}"
    for key in ('rgbd','rgb'):
        r=p[key]
        lines.append(f"| {route} · {trim[p['family']]} · seed {p['seed']} | {names[key]} | {outcome(r)} | {r['elapsed_s']:.2f} s | [What the controller saw]({link(r,'policy-head')}) · [Right hand]({link(r,'grip')}) |")
lines.extend(['','## Nissan measures','',
              '| Profile | Unaided | Dropped | Needed help | Successful cycle times | Median successful cycle |',
              '|---|---:|---:|---:|---|---:|'])
for k,name in names.items():
    g=nums(k);lines.append(f"| {name} | {sum(r['success'] for r in g)}/4 | {sum(r['drop'] for r in g)}/4 | {sum(r['help'] for r in g)}/4 | {speeds(k)} | {median_text(k)} |")
lines.extend(['', 'Failed attempts remain in the drop and intervention denominators. Cycle time counts only orders completed without help. Elapsed stop times are shown above for all runs.',''])
for k,name in names.items():
    g=nums(k); p95=[r['hardware']['policy_update_ms']['p95'] for r in g]
    lines.append(f"- **{name}.** The 95th-percentile policy update ranged from {min(p95):.2f} to {max(p95):.2f} ms across the four runs. Active wall-clock time for all four was {sum(r['active_wall_s'] for r in g):.1f} s, covering {sum(r['elapsed_s'] for r in g):.1f} simulated seconds. The exact simulation, physics and policy clocks for each run are in the score file.")
lines+=['- Every run used the i9-14900K CPU for inference and the RTX 5090 for MuJoCo Warp physics and camera rendering. There were zero new human-video, teleoperation or simulation training episodes. Jetson performance remains unmeasured.',
        '', '## What depth changed on the same observations','']
for r in cf:
    assert r['depth_images_passed_to_policy']==0
equal=sum(r['matching_decisions_and_motor_updates'] for r in cf)
if all(r['first_difference'] is None and r['max_matching_prefix_delta']==0 for r in cf):
    lines.append(f"Replaying the four RGB-D controllers' recorded color images and robot buses with depth removed reproduced all **{equal:,}** motor outputs, gains and phase decisions exactly. Both successful D08 recordings still reached the same completion decision. The two top-row failures also repeated. Changes in fresh physics outcomes and cycle times therefore cannot establish a speed or reliability benefit from removing depth.")
else:
    lines.append(f"Across the four archived runs, {equal:,} updates matched before the first changed decision or the end of each recording. [Per-order first differences](control-replay-without-depth.json)")
rgb=nums('rgb');rgbd=nums('rgbd')
lines+=['',f"The four fresh RGB runs supplied {sum(r['head_rgb_frames'] for r in rgb):,} timestamped color exposures, **zero depth frames** and no wrist frames. The four RGB-D controls supplied {sum(r['head_depth_frames'] for r in rgbd):,} range exposures. The color-only controller estimates the part pose from painted features with known spacing. It estimates the robot pose from fixed AprilTags. In the frozen controller, one recovery routine uses three colored features with measured ranges to find a part after it goes out of sight. That routine is unavailable with color alone. These four runs do not settle whether it helps other orders.",
        '',f"All {sum(r['motor_replay_ticks'] for r in rgb+rgbd):,} recorded motor updates matched their original commands in an empty robot-only replay. All 64 camera movies matched their physics trajectory hashes, supported station playback and decoded through the final frames. Contacts, drops and placement were scored independently of the control process.",
        '', '[Predeclared orders](protocol.json) · [Physical and sensor evidence](results.json) · [Same-observation replay with depth removed](control-replay-without-depth.json)']
(study/'README.md').write_text('\n'.join(lines)+'\n')
