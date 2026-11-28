"""Produce the 15-order scorecard from the predeclared station run IDs."""
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import median
from urllib.request import Request, urlopen

HERE=Path(__file__).resolve().parent
STATION='http://100.122.29.80:8770'

def scorecard():
    plan=json.loads((HERE/'protocol.json').read_text())
    with urlopen(STATION+'/api/whole-body/onboard', timeout=30) as response:
        station={r['slug']:r for r in json.load(response)['runs']}
    runs=[]
    for trial in plan['trials']:
        slug=f"{plan['cohort']}-{trial['seed']}-{plan['profile']}-s{trial['source']:02d}"
        if slug in station:
            run=station[slug]
            assert run['requested']==1 and run['attempted']==1 and run['by_order'][0]['source']==trial['source']
            assert run['provenance']['audit_passed'] and run['profile']==plan['profile']
            runs.append(run)
    assert len(runs)==15, 'The complete report requires 15 terminal runs.'
    assert len({r['revision'] for r in runs})==1
    assert all(r['policy_head'] for r in runs)
    incidents=json.loads((HERE/'drop-phases.json').read_text())
    assert incidents['scored_runs']==15 and incidents['scored_drops']==sum(r['drops'] for r in runs)
    evidence=json.loads((HERE/'replay-and-films.json').read_text())
    assert {e['run'] for e in evidence}=={r['slug'] for r in runs}
    assert all(e['command_delta']==0 and e['http_range']==206 for e in evidence)
    angles=('policy-head','wide','robot','head','grip','source','destination','eye')
    def camera_receipt(run):
        views=angles if run['recording'] else angles[:1]
        if run['recording']:
            assert abs(run['recording_seconds']-run['sim_seconds'])<.05
        for view in views:
            address=STATION+'/api/whole-body/video/onboard-'+run['slug']+'/'+view
            with urlopen(Request(address,headers={'Range':'bytes=0-1'}),timeout=15) as reply:
                assert reply.status==206 and reply.headers.get_content_type()=='video/mp4' and len(reply.read(2))==2
        return {'run':run['slug'],'views':list(views),'seconds':run['sim_seconds'],'replay_seconds':run['recording_seconds']}
    with ThreadPoolExecutor(max_workers=4) as pool:
        coverage=list(pool.map(camera_receipt,runs))
    (HERE/'published-views.json').write_text(json.dumps(coverage,indent=2)+'\n')
    complete_views=sum(len(c['views'])==len(angles) for c in coverage)
    cycles=[r['by_order'][0]['cycle_seconds'] for r in runs if r['completed_without_help']==1]
    successes=len(cycles)
    timing=f'{median(cycles):.2f} s median per unaided placement.' if cycles else 'No transfer completed unaided, so there is no successful cycle time.'
    drops=sum(r['drops'] for r in runs)
    help_count=sum(r['operator_interventions'] for r in runs)
    duration=sum(r['sim_seconds'] for r in runs)
    names={'lh_upper_b_pillar':'B-pillar trim','upper_hatch_finisher':'Hatch trim','back_door_finisher':'Back-door trim'}
    lines=['# Independent 15-cell holdout on the original pilot rack','',
           f'The G1 placed **{successes} of 15** parts without help. Every trial started at the source rack with a distinct, predeclared robot and stock pose. The 15 trials cover all three modeled trim families.','',
           f'- Parts dropped: {drops}/15 ({drops/15:.1%}).',f'- Human intervention required: {help_count}/15 ({help_count/15:.1%}).',
           f'- Cycle time: {timing}',f'- Simulated time across all trials, including failed attempts: {duration:.2f} s.',
           '- Training episodes for this fixed policy: '+', '.join(f"{sum(r['training_episodes'][k] for r in runs)} {k.replace('_',' ')}" for k in ('human_video','teleoperation','simulation'))+'.',
           '- Controller compute: '+', '.join(sorted({r['hardware']['inference_device'] for r in runs}))+'. Physics and camera compute: '+', '.join(sorted({r['hardware']['physics_device'] for r in runs}))+'. The Jetson was not tested.',
           '', '| Source → destination | Part | Placed unaided | Dropped | Help | Elapsed (sim s) | Terminal event | Recording |',
           '|---|---|---|---|---|---:|---|---|']
    for r in sorted(runs,key=lambda x:x['by_order'][0]['source']):
        o=r['by_order'][0]
        yes=lambda b:'Yes' if b else 'No'
        url=STATION+'/onboard?trial='+r['slug']+'&camera=policy-head'
        lines.append(f"| S{o['source']:02d} → D{o['destination']:02d} | {names[o['family']]} | {yes(r['completed_without_help'])} | {yes(o['drop'])} | {yes(o['operator_intervention'])} | {r['sim_seconds']:.2f} | {r['stop'].replace('_',' ')} | [Head camera]({url}) |")
    lines+=['','An independent reader of the saved trajectories identified the first qualifying drop by phase: '+', '.join(f'{p} ({n})' for p,n in sorted(incidents['criterion_phase'].items()))+'.',
            f"All {len(evidence)} head-camera movies were served from the team station. Seven additional full-length views were verified for {complete_views} of {len(evidence)} runs at publication. Replaying the recorded sensors reproduced {sum(e['ticks'] for e in evidence):,} control updates. The contact, optical and proxy-geometry limitations are documented in the study notes. [Experimental conditions](README.md) · [Per-run scores](independent-results.json) · [Sensor and video receipts](replay-and-films.json)",'']
    (HERE/'full-rack.md').write_text('\n'.join(lines))

if __name__=='__main__':
    scorecard()
