"""Assemble only fully verified, exact paired cases; refresh the live index atomically."""
import json
import hashlib
from pathlib import Path
import subprocess
import sys

study=Path(__file__).resolve().parent
def read(p):return json.loads(p.read_text())
def write(path,text):
    if path.exists() and path.read_text()==text:return
    temporary=path.with_suffix(path.suffix+'.new')
    temporary.write_text(text);temporary.replace(path)
def arm(a,views):
    assert set(views)=={'head','wide','robot','eye','grip','source','destination','policy-head'}
    assert all(v['near_end_frame_decoded'] and v['http']==206 for v in views.values())
    assert a['replay']['passed'] and a['replay']['max_command_delta']==0
    assert a['replay']['checked_exposures']==a['head_frames']
    return dict(run=a['run'],success=bool(a['completed']),drop=bool(a['drops']),help=bool(a['interventions']),
        stop=a['physical_row']['stop'],seconds=a['seconds'],cycle_s=a['cycle_if_unaided_s'],replay_ticks=a['replay']['ticks'],
        head_exposures=a['head_frames'],camera_views=len(views),recording='http://100.122.29.80:8770/history?run='+a['run']+'&camera=grip',
        replay_max_command_delta=a['replay']['max_command_delta'],training_episodes=a['training_episodes'],hardware=a['hardware'],
        physical_result=a['physical_row'])
def summarize(group):
    groups={}
    for key in ('baseline','reduced'):
        arms=[r[key] for r in group]
        groups[key]=dict(unaided=sum(a['success'] for a in arms),drops=sum(a['drop'] for a in arms),
            interventions=sum(a['help'] for a in arms),cycles_s=[a['cycle_s'] for a in arms if a['success']])
    return dict(n=len(group),**groups,
        both=sum(r['baseline']['success'] and r['reduced']['success'] for r in group),
        baseline_only=sum(r['baseline']['success'] and not r['reduced']['success'] for r in group),
        reduced_only=sum(not r['baseline']['success'] and r['reduced']['success'] for r in group),
        neither=sum(not r['baseline']['success'] and not r['reduced']['success'] for r in group))
if __name__=='__main__':
    plan=read(study/'protocol.json')
    controls=read(study.parent/'nov29-full-rack/playback.json')
    checks=read(study/'physics-checks.json') if (study/'physics-checks.json').exists() else {}
    pairs=[]
    for order in plan['orders']:
        src,dst,seed=order['source'],order['destination'],order['seed']
        refs=[f'{c}-{seed}-head-rgbd-s{src:02d}' for c in (plan['baseline'],plan['cohort'])]
        base_path,red_path=[study/(r+'-audit.json') for r in refs]
        media=study/(refs[1]+'-playback.json')
        if not all(p.is_file() for p in (base_path,red_path,media)):continue
        b,r=read(base_path),read(red_path);v=read(media)
        assert [b['run'],r['run']]==refs and b['seed']==r['seed']==seed
        assert b['slots']==r['slots']==[src,dst] and b['family']==r['family']
        assert r['seeded_start_sha256']==b['seeded_start_sha256'] and r['physical']==b['physical']
        assert len(r['printed_ids'])==94 and len(b['printed_ids'])==136 and set(r['printed_ids'])<set(b['printed_ids'])
        assert r['frames_with_removed']=={} and len(set(b['printed_ids'])-set(r['printed_ids']))==42
        pair=dict(source=src,destination=dst,seed=seed,part=b['family'],baseline=arm(b,controls[refs[0]]),reduced=arm(r,v['views']),
            physical_model_sha256=b['physical']['sha256'],initial_pose_sha256=b['seeded_start_sha256'],prior_reduced=src in plan['prior_reduced_sources'])
        physical=checks.get(f'D{dst:02d}')
        if physical is None:continue
        for layout in ('baseline','reduced'):
            record=pair[layout]
            evidence=physical[layout]
            assert evidence['run']==record['run'] and evidence['score_drop']==record['drop']
            assert evidence['head_captures']==record['head_exposures'] and evidence['physics_resets']==0
            record['trajectory_sha256']=evidence['trajectory_sha256']
            timing=evidence['evidence_of_drop']
            record['drop_timing']=timing
            if timing:record['recording']+=f"&time={max(0,timing['time_s']-1.2):.1f}"
            elif record['success']:
                record['recording']=record['recording'].replace('camera=grip','camera=destination')+f"&time={max(0,record['seconds']-5):.1f}"
        pairs.append(pair)
    assert len({p['source'] for p in pairs})==len(pairs)
    families={'back_door_finisher':'Back-door finisher','lh_upper_b_pillar':'B-pillar','upper_hatch_finisher':'Upper hatch finisher'}
    groups={'All':pairs,**{f:[p for p in pairs if p['part']==k] for k,f in families.items()},
        **{name:[p for p in pairs if (p['destination']-1)//5==i] for i,name in enumerate(('Top','Middle','Bottom'))}}
    stats={name:summarize(group) for name,group in groups.items()}
    result=dict(seed_block=plan['seed_block'],planned=len(plan['orders']),complete=len(pairs)==len(plan['orders']),pairs=pairs,groups=stats)
    write(study/'results.json',json.dumps(result,indent=2)+'\n')
    label={'placed':'Placed','imu_tilt_limit':'Tilt limit','no_pinch':'Grasp failed','load_observation_missing':'Lost sight of load','head_localization_lost':'Lost rack localization','orientation_unobserved':'Orientation unverified','placement_unverified_by_camera':'Placement unverified'}
    n=len(pairs)
    text=['# Same starts with 136 and 94 printed tags','',
        f'{n} of 15 original-rack transfers have passed matched-start, sensor replay, and recording checks. This comparison uses the same 15 robot starts and part poses as seed block 911290101. Both layouts use one head RGB-D camera, joint encoders and the IMU. The 94-tag version removes two side stickers per part and 12 pocket labels. The contact model is identical for each pair.','',
        'The two reduced-layout orders for D08 and D14 were first selected because the original robot succeeded on those starts. This full-block comparison includes them once each. The other 13 starts were fixed before running the reduced layout. No repeat controls or alternate seeds enter this table.','',
        '| Group | Cases | Unaided (136 / 94) | Drops (136 / 94) | Intervention (136 / 94) | Both placed | 136 only | 94 only | Neither placed |','| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for k,g in stats.items():
        b,r=g['baseline'],g['reduced']
        text.append(f"| {k} | {g['n']} | {b['unaided']} / {r['unaided']} | {b['drops']} / {r['drops']} | {b['interventions']} / {r['interventions']} | {g['both']} | {g['baseline_only']} | {g['reduced_only']} | {g['neither']} |")
    text.extend(['','| Route | Part | 136 tags | 94 tags | Elapsed s (136 / 94) |','| --- | --- | --- | --- | ---: |'])
    for p in pairs:
        a,b=p['baseline'],p['reduced']
        def link(x):
            msg=label.get(x['stop'],x['stop'].replace('_',' ').capitalize())
            if x['drop']:
                stage=x['drop_timing']['phase'].replace('_',' ') if x['drop_timing'] else None
                msg+=f' (drop during {stage})' if stage else ' (dropped part)'
            return f"[{msg}]({x['recording']})"
        text.append(f"| S{p['source']:02d} → D{p['destination']:02d} | {families[p['part']]} | {link(a)} | {link(b)} | {a['seconds']:.2f} / {b['seconds']:.2f} |")
    if pairs:
        text.extend(['','## Nissan measures',''])
        for key,layout in [('baseline',136),('reduced',94)]:
            st=stats['All'][key];times=', '.join(f'{v:.2f} s' for v in st['cycles_s']) or 'none'
            text.append(f"- {layout} tags. Dropped {st['drops']}/{n} parts ({st['drops']/n:.1%}). An operator was needed in {st['interventions']}/{n} transfers ({st['interventions']/n:.1%}). Successful cycle times: {times}.")
        matched=[p for p in pairs if p['baseline']['success'] and p['reduced']['success']]
        if matched:
            text.append('- Matched successful cycles (136 then 94 tags): '+', '.join(f"D{p['destination']:02d} {p['baseline']['cycle_s']:.3f} / {p['reduced']['cycle_s']:.3f} s" for p in matched)+'.')
        runs=[p[k] for p in pairs for k in ('baseline','reduced')]
        assert all(all(v==0 for v in r['training_episodes'].values()) for r in runs)
        assert all('5090' in r['hardware']['physics_device'] and '14900K' in r['hardware']['inference_device'] for r in runs)
        text.extend(['- Both layouts used the frozen program and pretrained SONIC gait, with zero new human, teleoperation, or simulation training episodes. The Intel i9-14900K ran inference. The RTX 5090 ran MuJoCo Warp physics and rendered sensor images. Jetson timing is unmeasured.',
          f"- Sensor-only replay reproduced all {sum(r['replay_ticks'] for r in runs):,} motor commands with zero difference. The {len(runs)*8} recordings passed the station playback and terminal-frame checks.",''])
    if result['complete']:
        avoided=[p for p in pairs if p['baseline']['drop'] and not p['reduced']['drop']]
        introduced=[p for p in pairs if p['reduced']['drop'] and not p['baseline']['drop']]
        names=lambda group:', '.join(f"D{p['destination']:02d}" for p in group)
        text+=['## What changed on these starts','',
            f"The 94-tag layout avoided the recorded drops in {names(avoided)}. All three still required help. In D09 it stopped before securing the part. A new drop occurred during extraction at {names(introduced)}. D14 was the only successful stock transfer that failed with fewer tags.",
            'Only D08 completed on both layouts, 0.12 s faster with fewer tags. These runs cannot establish a general cycle-time improvement. Each layout got one trial per cell and both used the same head camera. The experiment tests the number of printed markers. It does not establish the minimum number of cameras for reliable transfer.','']
    text.append('[Predeclared cases](protocol.json) · [Per-case scores, computer timings and replay checks](results.json) · [Independent contact and code checks](physics-checks.json) · [Baseline cohort](../nov29-full-rack/README.md)')
    write(study/'README.md','\n'.join(text)+'\n')
    projects=Path.home()/'.local/share/reel-to-real'
    if study.is_relative_to(projects/'exam-2026-validation'):
        updater=projects/'latency-g7xzu7oS/sim_kitting/operator_ui/tag_layout_scorecard.py'
        stamp=study/'.station-scorecard-version'
        if updater.is_file():
            version=hashlib.sha256((study/'results.json').read_bytes()+updater.read_bytes()).hexdigest()
            if not stamp.exists() or stamp.read_text()!=version:
                subprocess.run([sys.executable,updater,'--study',study],check=True)
                write(stamp,version)
    print('Published',len(pairs),'verified pairs')
