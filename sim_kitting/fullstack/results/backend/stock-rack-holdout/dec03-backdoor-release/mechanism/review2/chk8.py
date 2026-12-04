"""Orders (8 control orders, fixq logs): during top-row lowering -> hand-open, split the change of the estimate's
lateral error into (a) jumps applied at camera fixes (est after - odometry prediction) and (b) odometry-step error
(odometry step - true step). Rack lateral, mm. Scorer-side."""
import json,glob,sys,numpy as np
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
M='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-orders-shelf-signs/mechanism/fixq-control/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
lat=lambda v: (np.r_[v,0]@C.rz(C.YAW['target']))[1]*1000
rows=[]; keep=[]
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
        rows.append((o['destination'],o['accepted'],tot,jump,odo,nfix,E[b]['t']-E[a]['t'])); keep.append(dict(run=run,order=n,tot=tot,jump=jump,odo=odo))
A=np.array(rows,float); print('n=%d placements; check: total = jumps + odometry, max residual %.2f mm'%(len(A),np.abs(A[:,2]-A[:,3]-A[:,4]).max()))
print('|change| medians: total %.1f, fix jumps %.1f, odometry %.1f mm; sd: total %.1f, jumps %.1f, odometry %.1f; fixes per lowering %.0f in %.2f s'%(*np.median(abs(A[:,2:5]),0),*A[:,2:5].std(0),np.median(A[:,5]),np.median(A[:,6])))
for d in ((1,3),(2,4),(5,)):
    for acc in (1,0):
        B=A[np.isin(A[:,0],d)&(A[:,1]==acc)]
        if len(B): print(' D',d,'seated' if acc else 'lost','n=%2d median total %+.1f jumps %+.1f odometry %+.1f | sd %.1f %.1f %.1f'%(len(B),*np.median(B[:,2:5],0),*B[:,2:5].std(0)))

P={(r['run'],r['order']):r for r in json.load(open('/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-backdoor-release/mechanism/perplace.json'))}
O=[]
for k in keep:
    r=P.get((k['run'],k['order']))
    if r is None: continue
    now=r['h1goal']; O.append((r['dest'],r['acc'],now,r['dh'],k['tot'],k['jump'],k['odo'],r['h1goal']-r['dh']+r['dh']+k['tot']-k['odo']))
O=np.array(O,float); print('pred - (now+jump) max', np.abs(O[:,7]-O[:,2]-O[:,5]).max())
for g,sel in (('all',np.ones(len(O),bool)),('D1/3',np.isin(O[:,0],(1,3))),('D1/3 lost',np.isin(O[:,0],(1,3))&(O[:,1]==0))):
    B=O[sel]; s=lambda x: '%.1f/%.1f'%(np.median(abs(x)),np.percentile(abs(x),90))
    print(g,'n=%d'%len(B),'as built',s(B[:,2]),' k=1',s(B[:,2]+B[:,5]),' k=.81',s(B[:,2]+.81*B[:,5]),' k=.70',s(B[:,2]+.7*B[:,5]))
    c=np.polyfit(B[:,4],B[:,3],1)[0]; print('   in-sample slope dh~fixq total %.2f corr %.2f'%(c,np.corrcoef(B[:,3],B[:,4])[0,1]))
# compare with esterr-style change at stall-log ticks
from sim_kitting.fullstack import compact_cell as C
S='/home/r2r/.claude/jobs/8bea872a/tmp/stall/'
rows=[]
for k in keep:
    r=P.get((k['run'],k['order']))
    if r is None: continue
    L=json.load(open(S+k['run']+'.json'))['log']; t=np.load(R+k['run']+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    E=[e for e in L if e['order']==k['order']]; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
    err=lambda e: (C.local('target',np.r_[e['base'][:2],0])-C.local('target',np.r_[Q[int(np.argmin(abs(tm-e['simtime']))),:2],0]))[1]*1000
    rows.append((k['tot'],err(op[0])-err(lo[0]),r['dh']))
X=np.array(rows); print('orders n=%d: corr(fixq tot, esterr change) %.2f, median |diff| %.1f mm; corr(dh, esterr change) %.2f slope %.2f'%(len(X),np.corrcoef(X[:,0],X[:,1])[0,1],np.median(abs(X[:,0]-X[:,1])),np.corrcoef(X[:,2],X[:,1])[0,1],np.polyfit(X[:,1],X[:,2],1)[0]))
