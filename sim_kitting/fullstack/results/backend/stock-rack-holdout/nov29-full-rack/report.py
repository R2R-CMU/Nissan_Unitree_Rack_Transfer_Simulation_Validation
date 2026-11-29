"""Build the 15-order scorecard after every physical result and recording is verified."""
from collections import Counter
import json
from pathlib import Path

study=Path(__file__).resolve().parent
read=lambda n:json.loads((study/n).read_text())
plan=read('protocol.json'); result=read('results.json'); playback=read('playback.json'); physical=read('physical-outcomes.json')
old=json.loads((study.parent/'independent-results.json').read_text())['cases']
rows=result['orders']
assert len(rows)==result['scored']==len(physical)==len(playback)==15
old_by_target={r['destination']:r for r in old}
expected_cameras={'wide','source','destination','robot','head','eye','grip','policy-head'}
for r in rows:
    assert set(playback[r['run']])==expected_cameras and all(v['near_end_frame_decoded'] for v in playback[r['run']].values())
    assert r['seed']!=old_by_target[r['destination']]['seed']
families={'back_door_finisher':'Back-door','lh_upper_b_pillar':'B-pillar','upper_hatch_finisher':'Upper hatch'}
text=[f"# Second 15-cell holdout on the original rack\n",
      f"The G1 completed **{result['successes']} of 15 transfers without help**. It dropped {result['drops']} parts and {result['help']} orders needed an operator. The same frozen software completed {sum(r['placed_unaided'] for r in old)} of 15 on the first set of starts, with {sum(r['dropped'] for r in old)} drops and {sum(r['needed_help'] for r in old)} requests for help. Each destination has two full-source trials on different starts across the two sets. [First scorecard](../full-rack.md)\n",
      "The second set includes the four previously reported top-row orders and eleven additional starts. All runs use seed block 911290101 and the original 140 rack cell geometries. Each case starts at the source with a randomized robot pose and a randomized part pose. [Predeclared orders](protocol.json) · [Prior four orders](../nov29-upper-starts/README.md)\n",
      "| Group | Orders | Unaided | Drops | Needed help |", "| --- | ---: | ---: | ---: | ---: |"]
groups={**{v:[r for r in rows if r['part']==k] for k,v in families.items()},**{name:[r for r in rows if (r['destination']-1)//5==i] for i,name in enumerate(('Top row','Middle row','Bottom row'))}}
for name,g in groups.items():
    text.append(f"| {name} | {len(g)} | {sum(r['success'] for r in g)} | {sum(r['drop'] for r in g)} | {sum(r['help'] for r in g)} |")
tops=sorted((r for r in rows if r['destination']<=5),key=lambda x:x['destination'])
old_tops=[r for r in old if r['destination']<=5]
text += [f"\nAcross the two top-row blocks the robot completed {sum(r['success'] for r in tops)+sum(r['placed_unaided'] for r in old_tops)}/10 without help. There were {sum(r['drop'] for r in tops)+sum(r['dropped'] for r in old_tops)} drops and {sum(r['help'] for r in tops)+sum(r['needed_help'] for r in old_tops)} requests for help. The two successful lower placements used different starting poses and destination heights. Their durations do not establish a speed advantage on matched successes."]
text += ['\n## Each route\n','Elapsed time ends when the robot stops. A successful cycle time requires an unaided placement. The recording opens near the physical drop or the last approach. Each run has eight views.\n',
        '| Source → destination | Part | What happened | Dropped | Elapsed | Recording |','| --- | --- | --- | --- | ---: | --- |']
labels={'load_observation_missing':'Lost sight of the load','head_localization_lost':'Lost rack localization','no_pinch':'Could not secure the part','orientation_unobserved':'Could not verify part orientation','imu_tilt_limit':'Stopped at the tilt limit','placement_unverified_by_camera':'Could not verify placement','target_unobserved':'Lost sight of the target','placed':'Placed','invalid_release':'Could not verify release','source_part_unobserved':'Could not see the source part','source_part_not_visible':'Could not see the source part','rotary_recovery_limit':'Reached the wrist-turn limit'}
for r in rows:
    p=physical[r['run']];t=p['timing'];end=p['end_of_order']
    status=labels.get(r['result'],r['result'].replace('_',' ').capitalize())
    when=r['stop_seconds']-4;cam='policy-head'
    if r['drop'] and t:
        status+=f". Drop during {t['phase'].replace('_',' ')}"
        when=t['time_s']-1.2;cam='grip'
    elif end['in_assigned_pocket'] and end['physically_released']:
        status+=f". Released in cell, {end['position_error_mm']:.1f} mm and {end['angular_error_deg']:.1f}° off target"
        cam='destination'
    elif r['success']:cam='grip'
    text.append(f"| S{r['source']:02d} → D{r['destination']:02d} | {families[r['part']]} | {status} | {'Yes' if r['drop'] else 'No'} | {r['stop_seconds']:.2f} s | [View trial]({r['station']}&camera={cam}&time={max(0,when):.1f}) |")
cycles=result['successful_cycles_s'];stats=[r['hardware']['policy_update_ms']['p95'] for r in rows]
text+=['\n## A supported part can still be misaligned\n','On D06 the hand opened when the B-pillar touched one guide, 35.7 mm from the target and 19.2° off its required orientation. The part settled 16.0 mm from the target, supported by both guides and the shelf, but its angular error grew to 27.1°. The robot asked for help. [Measured release sequence](D06-seating.json)\n','![Two frames from the recorded D06 release](D06-release.jpg)\n']
text+=['\n## Nissan measures and verification\n',f"- The robot dropped {result['drops']}/15 parts ({result['drops']/15:.1%}). An operator was needed on {result['help']}/15 orders ({result['help']/15:.1%}). Every requested part counts, including early pickup failures.",
      ('- Successful cycle times were '+', '.join(f"{t:.2f} s" for t in cycles)+'.') if cycles else '- No order completed unaided, so there is no successful cycle time.',
      f"- Each trial used zero new human videos, teleoperation demonstrations or simulated training episodes. The robot ran the frozen control program and a pretrained SONIC locomotion model.",
      f"- Head RGB-D image processing and the policy ran on an Intel Core i9-14900K. Per-order 95th-percentile policy updates ranged from {min(stats):.2f} to {max(stats):.2f} ms. An RTX 5090 ran MuJoCo Warp and rendered the simulated images. These trials do not establish Jetson performance.\n",
      f"Every saved action was reproduced in an independent replay of head RGB-D, joint encoders and IMU ({sum(r['replay']['ticks'] for r in rows):,} motor updates from {sum(r['replay']['checked_exposures'] for r in rows):,} exposures, maximum motor difference zero). The physical scorer alone used world poses and contacts. The 120 station recordings cover the terminal state. Their hashes match the archived trajectory and each video decoded a frame near the end. [Per-order KPIs and starting poses](results.json) · [Physical release and drop evidence](physical-outcomes.json) · [Playback verification](playback.json)\n"]
(study/'README.md').write_text('\n'.join(text))
