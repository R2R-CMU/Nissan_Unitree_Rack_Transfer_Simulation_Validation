"""Reads protocol.json (dec05-orders-rackcam) as registered; no pass bar. Also pools repeat pairs with dec05-orders-baseline."""
import json,collections,statistics as st,glob
from pathlib import Path
S=Path(__file__).resolve().parent; p=json.loads((S/'protocol.json').read_text())
R=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
UN=lambda o: bool(o['accepted'] and not o.get('robot_requested_help') and not o.get('operator_intervention'))
KEYS=('orientation_unobserved','placement_unverified_by_camera','head_localization_lost','unattempted')
def score(run):
    f=R/run/'onboard-score.json'
    if not f.exists(): return None
    s=json.loads(f.read_text()); bo=s['by_order']
    top_bd=[o for o in bo if o.get('family')=='back_door_finisher' and 1<=int(o.get('destination') or 0)<=5]
    return dict(unaided=sum(map(UN,bo)),placed=sum(bool(o['accepted']) for o in bo),attempted=s['attempted'],sim_s=s['sim_seconds'],stop=s['stop'],
                stops=collections.Counter(o['stop'] for o in bo if not UN(o)),top_bd=(sum(map(UN,top_bd)),len(top_bd)))
def first(seed):
    s=score(f"stock-posture3-gh-{seed}-head-wrist-rgbd-shipment"); return s and s['unaided']
rows=[dict(c,s=score(f"{p['cohort']}-{c['seed']}-{c['profile']}-shipment{c['suffix']}")) for c in p['cases']]
print('scored %d of %d'%(sum(bool(r['s']) for r in rows),len(rows)))
print('%-8s %-11s %7s %6s %9s %8s %-8s %s'%('arm','seed','unaided','placed','attempted','sim s','topBD','stop'))
for r in rows:
    s=r['s']
    if s: print('%-8s %-11s %7d %6d %9d %8.0f %-8s %s'%(r['arm'],r['seed'],s['unaided'],s['placed'],s['attempted'],s['sim_s'],'%d/%d'%s['top_bd'],s['stop'][:50]))
    else: print('%-8s %-11s missing'%(r['arm'],r['seed']))
by={(r['arm'],r['seed']):r['s'] for r in rows if r['s']}
pairs=[(by[('full',s)]['unaided'],by[('rackcam',s)]['unaided'],s) for s in sorted({r['seed'] for r in rows}) if ('full',s) in by and ('rackcam',s) in by]
if pairs:
    d=[b-a for a,b,_ in pairs]
    print('\nrackcam - full, same day, %d seeds: mean %+.2f; rackcam better %d, worse %d, equal %d'%(len(d),st.mean(d),sum(x>0 for x in d),sum(x<0 for x in d),sum(x==0 for x in d)))
    print('means: full %.2f rackcam %.2f; Dec 3/4 first runs of these seeds %.2f'%(st.mean(a for a,_,_ in pairs),st.mean(b for _,b,_ in pairs),st.mean(first(s) for *_,s in pairs)))
for arm in ('full','rackcam'):
    c=collections.Counter(); tb=[0,0]
    for (a,_),s in by.items():
        if a==arm: c.update(s['stops']); tb[0]+=s['top_bd'][0]; tb[1]+=s['top_bd'][1]
    print(arm,'stops:',{k:c.get(k,0) for k in KEYS},'| other:',{k:v for k,v in c.items() if k not in KEYS},'| top-row back doors unaided %d of %d'%tuple(tb))
rep=[(first(r['seed']),r['s']['unaided']) for r in rows if r['arm']=='full' and r['s']]
B=json.loads((S.parent/'dec05-orders-baseline/protocol.json').read_text())
for c in B['cases']:
    if c['kind']=='repeat':
        s=score(f"{B['cohort']}-{c['seed']}-{c['profile']}-shipment{c['suffix']}")
        if s: rep.append((first(c['seed']),s['unaided']))
if len(rep)>=3:
    a,b=zip(*rep); print('\nrepeat pairs (Dec 3/4 first run, Dec 5 rerun), n=%d: corr %.2f, mean |diff| %.2f, sd first %.2f, sd rerun %.2f'%(len(rep),st.correlation(a,b),st.mean(abs(x-y) for x,y in rep),st.stdev(a),st.stdev(b)))
    print('  pairs:',rep)
