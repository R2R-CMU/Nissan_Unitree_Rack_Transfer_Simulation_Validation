"""Offline: from the start of 'insert' to the first tick of 'open', blend only fixes with enough signs in view
(otherwise odometry alone), gain .55 unchanged. Odometry steps recovered exactly from the logged estimates (see
gain.py). Error at hand-open v truth, by family and top-row pocket. Scorer-side."""
import json,glob,numpy as np,collections,sys
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
M='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-orders-shelf-signs/mechanism/fixq-control/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
BIG=set(range(196,201)); SMALL=set(range(330,350))
RULES={'as built':lambda ids:True,
       '>=2 signs':lambda ids:len(ids)>=2,
       '>=3 signs':lambda ids:len(ids)>=3,
       '>=3 big or >=2 small':lambda ids:len(ids&BIG)>=3 or len(ids&SMALL)>=2,
       'not 1 sign, not 2 big only':lambda ids:len(ids)>=2 and not (len(ids)==2 and ids<=BIG)}
out=collections.defaultdict(lambda: collections.defaultdict(list)); skipped=collections.Counter(); total=0
for lf in sorted(glob.glob(M+'*.json')):
    run=lf.split('/')[-1][:-5]; L=json.load(open(lf))['log']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    for n,o in enumerate(sc['by_order']):
        E=[e for e in L if e['order']==n]
        ins=[k for k,e in enumerate(E) if e['phase']=='insert']; op=[k for k,e in enumerate(E) if e['phase']=='open']
        if not ins or not op or ins[0]==0: continue
        a,b=ins[0],op[0]; i=int(np.argmin(abs(tm-E[b]['t']))); truth=Q[i,:2]
        key=('D%d'%o['destination']) if o['destination']<=5 else o['family'][:6]
        for name,rule in RULES.items():
            est=np.array(E[a-1]['est'][:2])
            for k in range(a,b+1):
                prev=np.array(E[k-1]['est'][:2]); cur=np.array(E[k]['est'][:2])
                if E[k]['used'] and E[k]['fix'] is not None:
                    fx=np.array(E[k]['fix'][:2]); step=(cur-.55*fx)/.45-prev; pred=est+step
                    if rule(set(E[k]['ids'] or [])): est=pred+.55*(fx-pred)
                    else:
                        est=pred
                        if name=='>=3 signs': skipped[key]+=1
                    if name=='>=3 signs': total+=1
                else: est=est+(cur-prev)
            d=(C.local('target',np.r_[est,0])-C.local('target',np.r_[truth,0]))[:2]*1000
            out[key][name].append(np.linalg.norm(d))
print('median (p90) planar error at hand-open, mm')
for k in ('D1','D2','D3','D4','D5','lh_upp','upper_'):
    G=out[k]; print('%-7s n=%2d '%(k,len(G['as built']))+' | '.join('%s %4.1f (%4.1f)'%(nm,np.median(G[nm]),np.percentile(G[nm],90)) for nm in RULES))
print('share of fixes skipped by >=3 signs:',{k:round(v/max(1,total),3) for k,v in skipped.items()})
