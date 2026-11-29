"""Write study evidence after the physics, audit and complete viewer checks finish."""
import json
from pathlib import Path
from run import cfg,study,folder,parent
def load(p):return json.loads(p.read_text())
layout=load(study/'reduced-layout.json')
sizes={'control':13,'reduced':len(layout['kept_ids']),'zero':0}
trials=[]
for c in cfg['cases']:
    runs={}
    for arm in ('reduced','zero'):
        f=folder(arm,c)
        audit=load(study/(f.name+'-audit.json'))
        pair=(('candidate',arm),('control','control'))
        for typ,study_arm in pair:
            val=audit[typ];n=val['run']
            media=(parent/'route-subset' if typ=='control' else study)/(n+'-views.json')
            receipt=load(media)
            assert len(receipt['views'])==8 and receipt['trajectory_sha256']==val['trajectory_sha256']
            assert all(k['http']==206 and k['near_end_frame_decoded'] for k in receipt['views'].values())
            assert set(val['ids'])==set(load(study/('zero-layout.json' if study_arm=='zero' else 'reduced-layout.json'))['installed_ids' if study_arm=='control' else 'kept_ids'])
            assert val['replay']['passed'] and val['replay']['max_command_delta']==0
            if study_arm=='zero':assert val['tag_fixes']==0 and val['stop']=='head_localization_unavailable'
            out=dict(id=n,markers=sizes[study_arm],score=val['score'],unaided=val['completed'],drops=val['drops'],human=val['interventions'],elapsed_s=val['elapsed_s'],wall_time_s=val['active_wall_s'],real_time_factor=val['real_time_factor'],stop=val['stop'],actual_fixes=val['tag_fixes'],capture_count=val['head_rgb_count'],ticks=val['replay']['ticks'],ids_in_actual_images=val['detected_ids'],hardware=val['hardware'],training=val['training'],trajectory_sha256=receipt['trajectory_sha256'],views=receipt['views'],link=f'http://100.122.29.80:8770/history?run={n}&camera=policy-head')
            if study_arm in runs:assert out==runs[study_arm]
            runs[study_arm]=out
    same=load(study/f"same-frames-{c['seed']}.json");same.pop('rows')
    trials.append(dict(**c,layouts=runs,same_view=same))
def total(a,k):return sum(v['layouts'][a][k] for v in trials)
summary={a:dict(physically_accepted=sum(int(v['layouts'][a]['score']['accepted']) for v in trials),completed=total(a,'unaided'),drops=total(a,'drops'),human=total(a,'human'),trials=len(trials),cycle_times_s=[v['layouts'][a]['elapsed_s'] for v in trials if v['layouts'][a]['unaided']]) for a in sizes}
(study/'results.json').write_text(json.dumps(dict(training_frames=layout['training_frame_count'],installed=layout['kept_ids'],summary=summary,cases=trials),indent=2)+'\n')
md=['# How many fixed markers does the G1 need on the D08 route?','',
    f"With eight markers, the G1 seated the part on {summary['reduced']['physically_accepted']} of two attempts and finished unaided on {summary['reduced']['completed']} of two. With 13 markers, it seated the part on {summary['control']['physically_accepted']} of two attempts and finished unaided on {summary['control']['completed']} of two. With zero markers, the controller could not establish its starting position on either run.",
    '', 'All three layouts used one G1 head RGB camera, joint encoders and an IMU. Both racks kept their original collision geometry, mounts and cells. The parts kept their painted features and raised visual landmarks. The only software change was which fixed-tag IDs belonged to the map. No robot or part position from the simulation was available to the controller.',
    '', '![Three genuine head-camera exposures from the same robot and part starting pose](head-views.jpg)','',
    '| Start | Printed markers | Physically placed | Completed unaided | Dropped | Help | Time to outcome | Result |','|---|---:|---:|---:|---:|---:|---:|---|']
for row in trials:
    c=row['seed']
    for arm in sizes:
        x=row['layouts'][arm];md.append(f"| {c} | {sizes[arm]} | {int(x['score']['accepted'])} | {x['unaided']} | {x['drops']} | {x['human']} | {x['elapsed_s']:.3f} s | [{x['stop'].replace('_',' ')}]({x['link']}) |")
md+=['','Time to outcome includes failures. Successful cycle times are listed separately in the scores. These two validation starts were held out of marker selection. Their outcomes under the 13-tag controller were already known. The two cases do not establish a hardware minimum across the rack.','',
     '## Where the eight markers came from','',
     'The source rack kept '+', '.join(str(x) for x in layout['kept_ids'] if x<190 or 300<=x<330)+'. The destination rack kept '+', '.join(str(x) for x in layout['kept_ids'] if (190<=x<300 or x>=330))+'.',
     '',f"Two earlier simulated robot runs supplied {layout['training_frame_count']} training images. In {layout['single_or_more']} of them the camera saw at least one of the thirteen markers. Eight was the smallest subset that kept one visible marker in all those images. The number of images with two or more signs fell from {layout['control_two_or_more']} to {layout['reduced_two_or_more']}. The floor, walls and parts carried no printed tags.",'',
     '## Same images, fewer markers','',
     'On each archived 13-marker run we gave both versions of the pose estimator the exact same RGB frames, camera calibration and inertial attitude. The eight-marker calculation ignored prints outside its map. The normal controller still received the original estimate and reproduced all its recorded motor commands. The positional differences below compare two camera estimates. Physical accuracy requires an independent position reference.','',
     '| Start | Frames | 13-marker estimates | 8-marker estimates | Zero-marker estimates | 95th percentile horizontal difference |','|---|---:|---:|---:|---:|---:|']
for row in trials:
    m=row['same_view'];md.append(f"| {row['seed']} | {m['head_count']} | {m['estimate13']} | {m['estimate8']} | {m['estimate0']} | {m['pair_xy_delta_mm']['p95']:.1f} mm |")
physics=load(study/'optical-errors.json')
md+=['','Using only the exposures where *both* estimators returned a pose, we compared each result with the physical pelvis position after the run. The 95th-percentile horizontal errors were '+
     ' and '.join(f"{v['errors']['13']['xy_mm']['p95']:.1f}/{v['errors']['8']['xy_mm']['p95']:.1f} mm on seed {seed}" for seed,v in physics.items())+
     ' for 13/eight markers. The controller never received the physical reference. [Pose scoring](optical-errors.json)']
for row in trials:
    v=row['layouts']['reduced']
    if v['score']['accepted'] and not v['unaided']:
        s=v['score'];receipt=load(study/(v['id']+'-release-check.json'))
        verify=[r for r in receipt['rows'] if r['phase']=='verify_placement']
        md+=['',f"On seed {row['seed']}, the eight-tag G1 left the part in D08, {s['position_error_mm']:.2f} mm and {s['angular_error_deg']:.2f}° from its target, with zero drops. It still asked for help. During withdrawal and final verification, the head camera supplied {receipt['distinct_release_exposures']} distinct release exposures, returned {receipt['pose_seen']} part poses and accepted {receipt['positive']} release observations. During final verification, the camera confirmed {sum(r['decision'] is True for r in verify)} of {len(verify)} exposures. [Read the head-camera decisions]({v['id']}-release-check.json)"]
md+=['','The zero-marker baseline tests the current localization algorithm, which needs a surveyed visual landmark before it can command a transfer. A system using a natural-feature map or a different localization method would need its own test.',
     '', '## Evidence','', 'All six runs have an independent motor-command replay and eight full-duration station recordings. The RTX 5090 ran MuJoCo Warp and the i9-14900K ran inference. None of the six orders used new human-video, teleoperation or simulation training episodes. The two earlier training recordings above informed placement of the printed markers.',
     '', '[Predeclared test](protocol.json) · [Exact layout selection](reduced-layout.json) · [Scores, camera counts, and recording checks](results.json)']
(study/'README.md').write_text('\n'.join(md)+'\n')
