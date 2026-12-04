# (b) full hand-level estimate error (incl. yaw) change v dh ; (c) jumps2 counterfactual with slope scaling
import json,glob,collections,numpy as np,mujoco
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
S='/home/r2r/.claude/jobs/8bea872a/tmp/'
MD='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-backdoor-release/mechanism/'
P=json.load(open(MD+'perplace.json')); logs={}
for pat in (S+'stall/stock-posture3-gh-[0-9]*.json',S+'lanes/stock-posture3-gh-bdpilot-*.json'):
    for f in glob.glob(pat): D=json.load(open(f)); logs[D['run']]=D['log']
out=[]; cache={}
for r in P:
    run=r['run']
    if run not in cache:
        t=np.load(R+run+'/trajectory.npz',allow_pickle=True); m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); cache={run:(t['time'],t['qpos'],m,mujoco.MjData(m),m.site('grasp_center').id)}
    tm,Q,m,d,sid=cache[run]
    E=[e for e in logs[run] if e['order']==r['order']]; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
    def s(e):
        i=int(np.argmin(abs(tm-e['simtime']))); d.qpos[:]=Q[i]; mujoco.mj_kinematics(m,d); ht=C.local('target',d.site_xpos[sid])[1]
        return (e['hand'][1]-ht)*1000   # sensed - true at the hand (incl. yaw)
    pos=lambda e: (C.local('target',np.r_[e['base'][:2],0])-C.local('target',np.r_[Q[int(np.argmin(abs(tm-e['simtime']))),:2],0]))[1]*1000
    out.append((r["dest"],r["dh"],s(op[0])-s(lo[0]),(op[0]["hand"][1]-lo[0]["hand"][1])*1000,r["acc"],r["kind"]=="order"))
A=np.array(out,float); print('identity check max |dh - (dsensed - dS)|: %.3f'%np.abs(A[:,1]-(A[:,3]-A[:,2])).max())
for g,sel in (('all',np.ones(len(A),bool)),('D1/3',np.isin(A[:,0],(1,3))),('orders D1/3 lost',np.isin(A[:,0],(1,3))&(A[:,4]==0)&(A[:,5]==1)),('D5',A[:,0]==5)):
    B=A[sel]; print(g,'n=%d var dh %.0f, var dsensed %.0f, var -d(sensed-true) %.0f, cov term %.0f; median dh %+.1f dsensed %+.1f -dS %+.1f; corr(dh,dsensed) %.2f'%(len(B),B[:,1].var(),B[:,3].var(),B[:,2].var(),-2*np.cov(B[:,3],B[:,2],bias=True)[0,1],np.median(B[:,1]),np.median(B[:,3]),np.median(-B[:,2]),np.corrcoef(B[:,1],B[:,3])[0,1]))
