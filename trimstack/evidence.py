"""Publish a limited numerical report. No thumbnails, customer assets, trajectories or camera geometry."""
import argparse,statistics as st
import numpy as np
from .job import STORE,read,sha,save
from .diag_guard import refuse_if_diagnostic

def one(name):
    f=STORE/name
    s=read(f/'state.json')
    cfg=read(f/'config.json')
    metrics=s.get('audit',{})
    refuse_if_diagnostic(name,audit=metrics,state=s,config=cfg)   # diagnostic-solver runs never enter a report
    # The log explicitly distinguishes preserved short endpoint observations from longer holds.
    summary=dict(run=name,revision=cfg['revision'],slot=cfg['slot'],profile=cfg['profile'],
        seed=cfg['seed'],backend=cfg['backend'],stock=cfg['stock'],walk=cfg.get('walk',False),
        depth=cfg['depth'],state=s['state'],stop=s.get('reason'),pose_ok=s.get('vision',{}).get('ok'),
        accepted_candidates=s.get('library'),planning_rejections=len(s.get('rejected',[])),
        selected=s.get('candidate'),warnings=metrics.get('solver_warnings'),
        robot_fixture_contact=bool(metrics['fixture_hits']) if 'fixture_hits' in metrics else None,
        transfer=False,scored=False)
    for k in ('pose_error_mm','final_pull_mm','peak_lift_mm','final_rear_mm','rack_free_hold_ms',
              'longest_free_hold_ms','supported_by_rack','clear_and_held','neighbor_drift_mm',
              'sim_seconds','wall_seconds','peak_control_nm','grip_drift_mm','grip_angle_deg',
              'extended_hold','withdraw_mm','min_floor_clearance_mm','min_front_clearance_mm','hold_ms','opposed_ms','retention_screen','peak_contacts','peak_constraints'):
        if k in metrics:summary[k]=metrics[k]
    summary['artifacts']={n:sha(f/n) for n in ['config.json','library.json','audit.json','bus.npz','trajectory.npz'] if (f/n).is_file()}
    return summary

def parity(first,second):
    a,b=[np.load(STORE/n/'trajectory.npz')['qpos'] for n in (first,second)]
    A,B=[np.load(STORE/n/'bus.npz')['ctrl'] for n in (first,second)]
    l=min(len(a),len(b)); k=min(len(A),len(B))
    return dict(cpu=first,gpu=second,delta_control_peak_nm=round(float(np.max(np.abs(A[:k]-B[:k]))),4),
        max_base_mm=round(float(1000*np.linalg.norm(a[:l,:3]-b[:l,:3],axis=1).max()),4),
        max_object_mm=round(float(1000*np.linalg.norm(a[:l,50:53]-b[:l,50:53],axis=1).max()),4),
        sampled_frames=l,cpu_steps=len(A),gpu_steps=len(B))

def run(studies):
    report={'scope':'Simulation development, never production or plant evidence. No scored transfers.',
        'rule':'Short endpoint metric uses at least 500 ms of uninterrupted thumb and opposing digit contact with the rear over 10 mm clear, no rack support or recorded robot-to-fixture hits. Does not establish retention.',
        'studies':{},'backend_pairs':[]}
    for study in studies:
        p=STORE/'studies'/study
        plan=read(p/'plan.json')
        status=read(p/'status.json')
        assert set(status['subprocess_exit'])==set(plan['tasks'])
        results=[one(n) for n in plan['tasks']]
        stock=[a for a in results if a['stock']]
        exp={'n':len(results),'completed_subprocesses':sum(not rc for rc in status['subprocess_exit'].values()),'plan_hash':sha(p/'plan.json'),
            'fixture_contact_trials':sum(bool(r['robot_fixture_contact']) for r in results),'rows':results}
        for family,lo,hi in [('short',13,24),('long',1,12),('pillar',25,30)]:
            rows=[r for r in results if lo<=int(r['slot'][1:])<=hi]
            if not rows:continue
            a=[r['final_pull_mm'] for r in rows if 'final_pull_mm' in r]
            exp[family]={'n':len(rows),'endpoint_checked':sum('clear_and_held' in r for r in rows),
                'endpoint_pass':sum(bool(r.get('clear_and_held')) for r in rows),
                'pull_mm_min_median_max': [min(a),round(st.median(a),2),max(a)] if a else None}
        if plan['suite']=='paired':
            for n in plan['tasks']:
                if '-native-' in n:report['backend_pairs'].append(parity(n,n.replace('-native-','-warp-')))
        report['studies'][study]=exp
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('out')
    p.add_argument('--studies',nargs='+',required=True)
    p.add_argument('--also',nargs='*',default=[])
    args=p.parse_args()
    result=run(args.studies)
    result['other_trials']=[one(n) for n in args.also]
    save(args.out,result)
