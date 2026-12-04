"""Orders (8 control orders, fixq logs): during top-row lowering -> hand-open, split the change of the estimate's
lateral error into (a) jumps applied at camera fixes (est after - odometry prediction) and (b) odometry-step error
(odometry step - true step). Rack lateral, mm. Scorer-side."""
import json,glob,sys,numpy as np
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
M='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-orders-shelf-signs/mechanism/fixq-control/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
lat=lambda v: (np.r_[v,0]@C.rz(C.YAW['target']))[1]*1000
rows=[]
for lf in sorted(glob.glob(M+'*.json')):
    run=lf.split('/')[-1][:-5]; L=json.load(open(lf))['log']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    for n,o in enumerate(sc['by_order']):
        if o['family']!='back_door_finisher' or o['destination']>5: continue
        E=[e for e in L if e['order']==n]; ks=[k for k,e in enumerate(E) if e['phase']=='lower']; ko=[k for k,e in enumerate(E) if e['phase']=='open']
        if not ks or not ko: continue
        a,b=ks[0],ko[0]; jump=0.; odo=0.; nfix=0
        tr=lambda k: Q[int(np.argmin(abs(tm-E[k]['t']))),:2]
        for k in range(a+1,b+1):
            prev=np.array(E[k-1]['est'][:2]); cur=np.array(E[k]['est'][:2]); ts=tr(k)-tr(k-1)
            if E[k]['used'] and E[k]['fix'] is not None:
                fx=np.array(E[k]['fix'][:2]); pred=(cur-.55*fx)/.45; jump+=lat(cur-pred); odo+=lat(pred-prev-ts); nfix+=1
            else: odo+=lat(cur-prev-ts)
        tot=lat((np.array(E[b]['est'][:2])-tr(b))-(np.array(E[a]['est'][:2])-tr(a)))
        rows.append((o['destination'],o['accepted'],tot,jump,odo,nfix,E[b]['t']-E[a]['t']))
A=np.array(rows,float); print('n=%d placements; check: total = jumps + odometry, max residual %.2f mm'%(len(A),np.abs(A[:,2]-A[:,3]-A[:,4]).max()))
print('|change| medians: total %.1f, fix jumps %.1f, odometry %.1f mm; sd: total %.1f, jumps %.1f, odometry %.1f; fixes per lowering %.0f in %.2f s'%(*np.median(abs(A[:,2:5]),0),*A[:,2:5].std(0),np.median(A[:,5]),np.median(A[:,6])))
for d in ((1,3),(2,4),(5,)):
    for acc in (1,0):
        B=A[np.isin(A[:,0],d)&(A[:,1]==acc)]
        if len(B): print(' D',d,'seated' if acc else 'lost','n=%2d median total %+.1f jumps %+.1f odometry %+.1f | sd %.1f %.1f %.1f'%(len(B),*np.median(B[:,2:5],0),*B[:,2:5].std(0)))
