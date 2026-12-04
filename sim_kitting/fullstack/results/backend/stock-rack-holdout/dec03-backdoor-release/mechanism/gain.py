"""Offline: re-run the position-fix blend with other gains during the at-rack phases (scorer-side truth).
From the logged estimate (after update) and accepted fixes, recover each tick's odometry step exactly
(no fix: step = est_k - est_k-1; fix with gain .55: step = (est_k - .55 fix)/.45 - est_k-1), then blend with gain g
from the start of 'insert' onward and report the planar error at the first tick of 'open'."""
import json,glob,numpy as np,collections,sys
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
M='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-orders-shelf-signs/mechanism/fixq-control/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
GAINS=(.55,.30,.15,.08,.04)
out=collections.defaultdict(lambda: collections.defaultdict(list))
for lf in sorted(glob.glob(M+'*.json')):
    run=lf.split('/')[-1][:-5]; L=json.load(open(lf))['log']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    for n,o in enumerate(sc['by_order']):
        E=[e for e in L if e['order']==n]
        ins=[k for k,e in enumerate(E) if e['phase']=='insert']; op=[k for k,e in enumerate(E) if e['phase']=='open']
        if not ins or not op or ins[0]==0: continue
        a,b=ins[0],op[0]
        i=int(np.argmin(abs(tm-E[b]['t']))); truth=Q[i,:2]
        for g in GAINS:
            est=np.array(E[a-1]['est'][:2])
            for k in range(a,b+1):
                prev=np.array(E[k-1]['est'][:2]); cur=np.array(E[k]['est'][:2])
                if E[k]['used'] and E[k]['fix'] is not None:
                    fx=np.array(E[k]['fix'][:2]); step=(cur-.55*fx)/.45-prev
                    pred=est+step; est=pred+g*(fx-pred)
                else:
                    est=est+(cur-prev)
            d=(C.local('target',np.r_[est,0])-C.local('target',np.r_[truth,0]))[:2]*1000
            out[(o['family'][:5],o['destination'])][g].append(np.linalg.norm(d))
fams=collections.defaultdict(lambda: collections.defaultdict(list))
for (f,dd),G in sorted(out.items()):
    if f=='back_': print('D%-2d n=%2d  '%(dd,len(G[.55]))+'  '.join('g %.2f: %5.1f'%(g,np.median(G[g])) for g in GAINS))
    for g in GAINS: fams[f][g]+=G[g]
for f,G in fams.items(): print('%-6s n=%3d  '%(f,len(G[.55]))+'  '.join('g %.2f: med %5.1f p90 %5.1f'%(g,np.median(G[g]),np.percentile(G[g],90)) for g in GAINS))
