import json,glob,collections,numpy as np,mujoco
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
S='/home/r2r/.claude/jobs/8bea872a/tmp/'
rows=[]
for pat in (S+'stall/stock-posture3-gh-[0-9]*.json',S+'lanes/stock-posture3-gh-bdpilot-*.json'):
  for f in sorted(glob.glob(pat)):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id; pid=m.body('pelvis').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher' or o['destination']>5: continue
        E=[e for e in L if e['order']==n]; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
        if not lo or not op: continue
        part=collections.Counter(ap[oi==n]).most_common(1)[0][0]; a=adr[part]
        i0=int(np.argmin(abs(tm-lo[0]['simtime']))); i1=int(np.argmin(abs(tm-op[0]['simtime'])))
        cen=C.world('target',C.cell('target',o['destination']-1))
        if np.abs((Q[i1,a:a+3]-cen)).max()>.1: continue
        def fk(i):
            d.qpos[:]=Q[i]; mujoco.mj_kinematics(m,d); return d.site_xpos[sid].copy(),d.xpos[pid].copy(),d.xmat[pid].reshape(3,3).copy()
        h0,p0,R0=fk(i0); h1,p1,R1=fk(i1)
        hb=R0.T@(h0-p0); hr=p1+R1@hb   # hand if fixed in pelvis frame
        yaw=lambda Rm: np.arctan2(Rm[1,0],Rm[0,0])
        lat=lambda w: C.local('target',w)[1]*1000
        rows.append((lat(h1)-lat(h0), lat(hr)-lat(h0), lat(p1)-lat(p0), np.degrees(yaw(R1)-yaw(R0)), lat(h1)-lat(hr)))
A=np.array(rows); print('n',len(A))
print('corr dh vs rigid-pelvis prediction %.2f ; vs pelvis translation (instant) %.2f'%(np.corrcoef(A[:,0],A[:,1])[0,1],np.corrcoef(A[:,0],A[:,2])[0,1]))
print('median |dh| %.1f, |rigid pred| %.1f, |pelvis transl| %.1f mm, |dyaw| %.2f deg, |hand rel pelvis lateral change| %.1f'%tuple(np.median(abs(A),0)))
print('R2 of dh ~ rigid pred: %.2f'%(1-np.var(A[:,0]-np.polyval(np.polyfit(A[:,1],A[:,0],1),A[:,1]))/np.var(A[:,0])))
