"""Reads protocol.json cases (as registered; no pass bar). Usage: python3 read.py"""
import json,collections,statistics as st,glob
from pathlib import Path
S=Path(__file__).resolve().parent; p=json.loads((S/'protocol.json').read_text())
R=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
UN=lambda o: bool(o.get('accepted') and not o.get('robot_requested_help') and not o.get('operator_intervention'))
FAM={'lh_upper_b_pillar':'pillar','upper_hatch_finisher':'hatch','back_door_finisher':'backdoor'}
def score(run):
    f=R/run/'onboard-score.json'
    if not f.exists(): return None
    s=json.loads(f.read_text()); bo=s.get('by_order',[])
    fam=collections.Counter(FAM.get(o.get('family'),'?') for o in bo if UN(o))
    return dict(unaided=sum(1 for o in bo if UN(o)),placed=sum(1 for o in bo if o.get('accepted')),
                attempted=len(bo),stop=s.get('stop'),sim_s=s.get('sim_seconds'),fam=dict(fam),stops=dict(collections.Counter(o.get('stop') for o in bo if not UN(o))))
rows=[]
for c in p['cases']:
    run=f"{p['cohort']}-{c['seed']}-{c['profile']}-shipment{c['suffix']}"; rows.append(dict(c,run=run,s=score(run)))
done=[r for r in rows if r['s']]
print('scored %d of %d'%(len(done),len(rows)))
print('%-9s %-11s %-11s %8s %7s %8s %s'%('arm','kind','seed','unaided','placed','sim s','family unaided'))
for r in rows:
    s=r['s']; print('%-9s %-11s %-11s %8s %7s %8s %s'%(r['arm'],r['kind'],r['seed'],s and s['unaided'],s and s['placed'],s and s['sim_s'],s and s['fam']))
old={}
for f in glob.glob(str(R/'stock-posture3-gh-*-head-wrist-rgbd-shipment/onboard-score.json')):
    seed=int(f.split('stock-posture3-gh-')[1].split('-')[0])
    if seed in {c['seed'] for c in p['cases'] if c['kind']=='new'}: continue   # this batch's new seeds are not 'earlier'
    s=json.load(open(f)); old[seed]=sum(1 for o in s.get('by_order',[]) if UN(o))
print('earlier adopted-controller orders: n=%d mean %.2f sd %.2f'%(len(old),st.mean(old.values()),st.stdev(old.values())))
rep=[r for r in done if r['kind']=='repeat']
if rep: print('repeats (Dec 3 -> Dec 5 unaided):',[(r['seed'],old.get(r['seed']),r['s']['unaided']) for r in rep],'mean |diff| %.2f'%st.mean([abs(old[r['seed']]-r['s']['unaided']) for r in rep]))
new=[r['s']['unaided'] for r in done if r['arm']=='full' and r['kind']=='new']
if new: print('new seeds unaided:',new,'mean %.2f; pooled with earlier: mean %.2f over %d'%(st.mean(new),st.mean(list(old.values())+new),len(old)+len(new)))
pairs=[(next((x['s']['unaided'] for x in done if x['arm']=='full' and x['seed']==r['seed']),None),r['s']['unaided'],r['seed']) for r in done if r['arm']=='headonly']
pairs=[q for q in pairs if q[0] is not None]
if pairs: print('head-only v full (same seed, this batch):',pairs,'mean diff %+.2f'%st.mean([b-a for a,b,_ in pairs]))
for r in done: print(r['arm'],r['seed'],'stops:',r['s']['stops'])
