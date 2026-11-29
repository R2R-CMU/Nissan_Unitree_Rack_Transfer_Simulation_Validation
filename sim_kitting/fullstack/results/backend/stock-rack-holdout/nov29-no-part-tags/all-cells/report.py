"""Publish exactly one verified 49 vs 94 pair per predeclared source and destination."""
import json
from pathlib import Path
import subprocess
import sys

study=Path(__file__).resolve().parent
previous=study.parent.parent/'nov29-all-cell-tag-comparison'
get=lambda p:json.loads(p.read_text())
def write(path,text):
    if path.is_file() and path.read_text()==text:return False
    temp=path.with_suffix(path.suffix+'.tmp');temp.write_text(text);temp.replace(path);return True
def score(g):
    pairs={}
    for name in ('baseline','reduced'):
        a=[p[name] for p in g]
        pairs[name]=dict(unaided=sum(x['success'] for x in a),drops=sum(x['drop'] for x in a),interventions=sum(x['help'] for x in a),cycles_s=[x['cycle_s'] for x in a if x['success']])
    return dict(n=len(g),**pairs,both=sum(p['baseline']['success'] and p['reduced']['success'] for p in g),baseline_only=sum(p['baseline']['success'] and not p['reduced']['success'] for p in g),reduced_only=sum(p['reduced']['success'] and not p['baseline']['success'] for p in g),neither=sum(not p['baseline']['success'] and not p['reduced']['success'] for p in g))
def playback(p):
    return set(p)=={'wide','source','destination','robot','head','grip','eye','policy-head'} and all(x['http']==206 and x['near_end_frame_decoded'] for x in p.values())
def collect():
    plan=get(study/'protocol.json');prior=get(previous/'results.json');assert prior['complete']
    traces=get(study/'physics-checks.json') if (study/'physics-checks.json').exists() else {}
    baseline={p['source']:p for p in prior['pairs']}
    rows=[]
    for o in plan['orders']:
        s,d,n=o['source'],o['destination'],o['seed'];control=baseline[s];orig=control['reduced']
        slug=f"{plan['cohort']}-{n}-head-rgbd-s{s:02d}"
        audit=study/f'S{s:02d}.json';film=study/(slug+'-playback.json')
        if s in plan['prior_reduced_sources']:
            # Reuse once; these three films are exported by the original diagnostic's worker.
            for dest,source in [(audit,study.parent/audit.name),(film,study.parent/(slug+'-views.json'))]:
                if not dest.is_file() and source.is_file():
                    write(dest,source.read_text())
        if not audit.is_file() or not film.is_file() or f'D{d:02d}' not in traces:continue
        a=get(audit);b=a['control'];c=a['candidate'];v=get(film)
        assert a['seed']==control['seed']==n
        assert a['initial_pose_sha256']==control['initial_pose_sha256'] and a['physical']['sha256']==control['physical_model_sha256']
        assert c['source']==b['source']==s and c['dest']==b['dest']==d and c['family']==b['family']==control['part']
        assert b['run']==orig['run'] and c['run']==v['run']==slug
        assert len(b['printed_ids'])==94 and len(c['printed_ids'])==49 and set(c['printed_ids'])=={x for x in b['printed_ids'] if x<400}
        assert not any(400<=int(x)<=474 for x in c['decoded_id_counts'])
        assert not any(v for k,v in c['fixes'].items() if 'printed serial' in k)
        assert orig['camera_views']==8 and playback(v['views']) and c['head_frames']>0
        assert (bool(b['completed']),bool(b['drops']),bool(b['help']),b['seconds'])==(orig['success'],orig['drop'],orig['help'],orig['seconds'])
        raw=c['accepted']
        check=traces[f'D{d:02d}']
        assert check['run']==slug and check['trajectory_sha256']==v['trajectory_sha256'] and check['baseline_trajectory']==orig['trajectory_sha256']
        assert check['capture_counts']=={'head':c['head_frames']} and check['source_change']=='onboard_labels.py'
        timing=check['drop_evidence']
        u=dict(run=slug,success=bool(c['completed']),drop=bool(c['drops']),help=bool(c['help']),cycle_s=c['seconds'] if c['completed'] else None,
            seconds=c['seconds'],stop=raw['stop'],physical_result=raw,hardware=c['hardware'],training_episodes=c['training_episodes'],camera_views=8,
            head_exposures=c['head_frames'],replay_ticks=c['replay_ticks'],replay_max_command_delta=0.,trajectory_sha256=v['trajectory_sha256'],
            recording='http://100.122.29.80:8770/history?run='+slug+'&camera='+('destination' if c['completed'] else 'grip')+
                f"&time={max(0,timing['time_s']-1.2 if timing else c['seconds']-4):.1f}",fixes=c['fixes'],drop_timing=timing)
        rows.append(dict(source=s,destination=d,seed=n,part=control['part'],prior_reduced=s in plan['prior_reduced_sources'],
            initial_pose_sha256=a['initial_pose_sha256'],physical_model_sha256=a['physical']['sha256'],baseline=orig,reduced=u))
    families={'back_door_finisher':'Back-door finisher','lh_upper_b_pillar':'B-pillar','upper_hatch_finisher':'Upper hatch finisher'}
    groups={'All':rows,**{v:[r for r in rows if r['part']==k] for k,v in families.items()},
        **{k:[r for r in rows if (r['destination']-1)//5==i] for i,k in enumerate(('Top','Middle','Bottom'))}}
    stats={k:score(g) for k,g in groups.items()};n=len(rows)
    results=dict(seed_block=plan['seed_block'],planned=15,complete=n==15,pairs=rows,groups=stats)
    path=study/'results.json';changed=write(path,json.dumps(results,indent=2)+'\n')
    lines=['# Can the G1 place parts with no printed tags on them?','',
        f'{n} of 15 matched original-rack orders have passed both sensor replay and all eight video checks. Both layouts retain the same 49 fixed tags, painted part features, head RGB-D camera, encoders and IMU. The 94-tag controls have three additional printed tags on each of the 15 parts. The 49-tag version removes those 45 part tags from the scene and pose reader.','',
        'The 15 robot and part starting poses are the original block 911290101. S01, S03 and S08 were already observed in the three-route diagnostic. The remaining twelve cases were fixed before this comparison ran. The fresh S08 repeats are outside this block.','',
        '| Group | Cases | Unaided (94 / 49) | Drops (94 / 49) | Help (94 / 49) | Both succeeded | 94 only | 49 only | Neither |','| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for k,g in stats.items():
        b,c=g['baseline'],g['reduced'];lines.append(f"| {k} | {g['n']} | {b['unaided']} / {c['unaided']} | {b['drops']} / {c['drops']} | {b['interventions']} / {c['interventions']} | {g['both']} | {g['baseline_only']} | {g['reduced_only']} | {g['neither']} |")
    lines+=['','| Route | Part | 94 tags | 49 fixed tags | Elapsed s (94 / 49) |','| --- | --- | --- | --- | ---: |']
    for p in rows:
        b,c=p['baseline'],p['reduced']
        def link(a):
            text=a['stop'].replace('_',' ').capitalize()
            if a['drop']:
                stage=a.get('drop_timing')
                text+=f" (drop during {stage['phase'].replace('_',' ')})" if stage else ' (drop)'
            return f"[{text}]({a['recording']})"
        lines.append(f"| S{p['source']:02d} → D{p['destination']:02d} | {families[p['part']]} | {link(b)} | {link(c)} | {b['seconds']:.2f} / {c['seconds']:.2f} |")
    if n:
        lines+=['','## Nissan measures','']
        for key,label in [('baseline','94 tags'),('reduced','49 fixed tags')]:
            x=stats['All'][key];times=', '.join(f'{t:.3f} s' for t in x['cycles_s']) or 'none'
            lines.append(f"- {label}. Dropped parts {x['drops']}/{n} ({x['drops']/n:.1%}). Human interventions {x['interventions']}/{n} ({x['interventions']/n:.1%}). Successful cycle times: {times}.")
        arms=[p[k] for p in rows for k in ('baseline','reduced')]
        assert all(all(x==0 for x in a['training_episodes'].values()) and '14900K' in a['hardware']['inference_device'] and '5090' in a['hardware']['physics_device'] for a in arms)
        lines+=['- No new human-video, teleoperation or simulation training episodes. CPU control and vision ran on the i9-14900K. The RTX 5090 ran MuJoCo Warp physics and rendered the simulated cameras. Jetson inference was not benchmarked.',
            f"- Replay of {sum(a['head_exposures'] for a in arms):,} original head exposures plus the encoder/IMU bus reproduced {sum(a['replay_ticks'] for a in arms):,} motor commands with zero difference. The {n*16} recordings include the final state. The unrestricted decoder saw no part serial IDs in any of the {sum(p['reduced']['head_exposures'] for p in rows):,} candidate head exposures. No markerless or mixed-part identification claim follows from these painted parts.",'']
    if n==15:
        matched=[p for p in rows if p['baseline']['success'] and p['reduced']['success']]
        gained=[p['destination'] for p in rows if p['reduced']['drop'] and not p['baseline']['drop']]
        avoided=[p['destination'] for p in rows if p['baseline']['drop'] and not p['reduced']['drop']]
        names=lambda cells:', '.join(f'D{i:02d}' for i in cells)
        lines+=['## What changed on the same starting poses','']
        for p in matched:
            b,c=p['baseline'],p['reduced'];diff=c['cycle_s']-b['cycle_s']
            lines.append(f"D{p['destination']:02d} completed in {b['cycle_s']:.3f} s with printed part tags and {c['cycle_s']:.3f} s without them, {abs(diff):.3f} s {'slower' if diff>0 else 'faster'} on this start. The fresh D08 seeds in the separate diagnostic are excluded here.")
        repairs=sum(x['reduced']['fixes'].get('head_coloured marks',0) for x in rows)
        depth=sum(x['reduced']['fixes'].get('head_coloured marks + depth',0) for x in rows)
        lines+=['',f"The 49-tag layout added recorded drops on {names(gained)} and avoided them on {names(avoided)}. Both layouts required help on these orders. Across all 15 starts, the candidate logged {repairs} part-pose estimates from painted features alone and {depth} from painted features plus depth. A single paired block cannot establish industrial reliability or the optimum number of tags.",'']
    lines.append('[Matched D08 frames](../D08-paired-views.jpg) · [Predeclared cases](protocol.json) · [Per-order KPIs](results.json) · [Trajectory and code checks](physics-checks.json) · [94-tag controls](../../nov29-all-cell-tag-comparison/README.md)')
    write(study/'README.md','\n'.join(lines)+'\n')
    helper=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/operator_ui/tag_layout_scorecard.py'
    marker=study/'.published-count'
    if helper.exists() and (changed or not marker.exists() or marker.read_text()!=str(n)):
        subprocess.run([sys.executable,helper,'--study',study],check=True);write(marker,str(n))
    print(n,'verified pairs',flush=True)
    return n
if __name__=='__main__':
    import time
    while collect()<15 and '--watch' in sys.argv:time.sleep(8)
