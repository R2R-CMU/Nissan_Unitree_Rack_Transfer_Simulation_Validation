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
    out.append((r['dest'],r['dh'],s(op[0])-s(lo[0]),pos(op[0])-pos(lo[0]),r['s0']-s(lo[0])))
A=np.array(out)
print('check s0 reproduces perplace: max diff %.3f'%np.abs(A[:,4]).max())
for nm,c in (('hand-level (pos+yaw)',2),('position only (esterr)',3)):
    print(nm,'corr %.2f slope %.2f'%(np.corrcoef(A[:,1],A[:,c])[0,1],np.polyfit(A[:,c],A[:,1],1)[0]))
    for dd in ((1,3),(2,4),(5,)):
        B=A[np.isin(A[:,0],dd)]; print('   D',dd,'n=%d corr %.2f slope %.2f'%(len(B),np.corrcoef(B[:,1],B[:,c])[0,1],np.polyfit(B[:,c],B[:,1],1)[0]))
