"""Per placement: change of the robot's base-position estimate error (estimate - truth, rack lateral) between
lowering start and hand-open, v the true hand's lateral change. If the arm holds the hand at a target fixed in the
robot's map, a change in estimate error moves the true hand by about minus that change. Scorer-side."""
import json,glob,sys,numpy as np
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
P=json.load(open('perplace.json')); logs={}
for pat in ('stock-posture3-gh-[0-9]*.json','../lanes/stock-posture3-gh-bdpilot-*.json'):
    for f in glob.glob(pat): D=json.load(open(f)); logs[D['run']]=D['log']
out=[]
for r in P:
    L=logs[r['run']]; t=np.load(R+r['run']+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    E=[e for e in L if e['order']==r['order']]; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
    err=lambda e: (C.local('target',np.r_[e['base'][:2],0])-C.local('target',np.r_[Q[int(np.argmin(abs(tm-e['simtime']))),:2],0]))[1]*1000
    out.append((r['dest'],r['kind'],r['acc'],r['dh'],err(op[0])-err(lo[0])))
A=np.array([o[3:] for o in out]); c=np.polyfit(A[:,1],A[:,0],1)
print('n=%d corr(true hand lateral change, change of estimate lateral error) %.2f; slope %.2f (expect about -1); R2 %.2f'%(len(A),np.corrcoef(A[:,0],A[:,1])[0,1],c[0],np.corrcoef(A[:,0],A[:,1])[0,1]**2))
for d in ((1,3),(2,4),(5,)):
    B=np.array([o[3:] for o in out if o[0] in d]); print(' D',d,'n=%d corr %.2f slope %.2f'%(len(B),np.corrcoef(B[:,0],B[:,1])[0,1],np.polyfit(B[:,1],B[:,0],1)[0]))
for kind in ('order','lane'):
    for acc in (True,False):
        B=np.array([o[3:] for o in out if o[1]==kind and o[2]==acc and o[0] in (1,3)])
        if len(B): print(kind,'D1/3','seated' if acc else 'lost',len(B),'median hand change %+.1f, estimate-error change %+.1f mm'%tuple(np.median(B,0)))
