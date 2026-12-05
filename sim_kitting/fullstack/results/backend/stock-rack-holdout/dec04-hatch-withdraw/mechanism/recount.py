"""Recount (2026-12-05). hwlane.py, leave.py and opendisp.py set a lane run's 'ok' with `o.get('help')`, a key the
score files do not have, so seven assisted lane placements (the adopted controller's Amendment 6 guard lanes: five
hatch, two back door) were counted as placed unaided. Order rows came from gh-where.json (correct fields) and are
unchanged. This reloads the saved rows (lane rows are in sorted run order; checked against stop and old ok below),
sets lane 'ok' from robot_requested_help / operator_intervention, writes *-corrected.json and reruns each script's
own summary code (the part after its json.dump) on the corrected rows into *-corrected.txt. Run from this folder."""
import json,sys,io,contextlib
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
UN=lambda o: bool(o['accepted'] and not o.get('robot_requested_help') and not o.get('operator_intervention'))
OLD=lambda o: bool(o['accepted'] and not o.get('help'))
score=lambda run: json.load(open(R+run+'/onboard-score.json'))['by_order'][0]
def summary(script):
    src=open(script).read().split('\n'); i=next(k for k,l in enumerate(src) if l.startswith('json.dump'))
    return '\n'.join(src[i+1:])
def run(script,ns,out):
    buf=io.StringIO()
    with contextlib.redirect_stdout(buf): exec(summary(script),ns)
    open(out,'w').write(buf.getvalue()); return buf.getvalue()
changed=set()
import numpy as np,collections,statistics as st
for k in ('hatch','backdoor'):
    rows=json.load(open(f'lane-{k}.json'))
    for r in rows:
        o=score(r['run']); assert r['ok']==OLD(o)
        if r['ok']!=UN(o): changed.add(r['run'])
        r['ok']=UN(o)
    json.dump(rows,open(f'lane-{k}-corrected.json','w'),indent=1)
    sys.argv=['hwlane.py',k]; print(run('hwlane.py',dict(rows=rows,sys=sys,np=np,json=json),f'lane-{k}-corrected.txt'),end='')
runs=sorted(r['run'] for k in ('hatch','backdoor') for r in json.load(open(f'lane-{k}.json')))
for name in ('leave','opendisp'):
    out=json.load(open(f'{name}.json')); lane=[r for r in out if r['kind']=='lane']; assert len(lane)==len(runs)
    for r,run_ in zip(lane,runs):
        o=score(run_); assert r['ok']==OLD(o) and r.get('stop',o['stop'])==o['stop']
        r['ok']=UN(o)
    json.dump(out,open(f'{name}-corrected.json','w'),indent=1)
    ns=dict(out=out,json=json,np=np,collections=collections,st=st)
    print(run(f'{name}.py',ns,f'{name}-corrected.txt'),end='')
print('lane runs whose ok changed:',len(changed),sorted(changed),file=sys.stderr)
