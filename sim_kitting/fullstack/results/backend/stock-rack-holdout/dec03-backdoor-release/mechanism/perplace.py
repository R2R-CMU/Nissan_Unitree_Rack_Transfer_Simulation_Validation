"""Per placement (top-row back doors, orders + lanes; door within 100 mm of the pocket at hand-open): true hand lateral
change from lowering start to hand-open; pelvis lateral change averaged over 0.4 s windows (half a gait cycle; the README quotes a rerun with 0.8 s) at both ends;
sensed-minus-true hand lateral at lowering start; first door contact with a V plate (s after lowering start); true hand
lateral minus goal at hand-open. Rack frame, mm. Scorer-side."""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for pat,kind in (('stock-posture3-gh-[0-9]*.json','order'),('../lanes/stock-posture3-gh-bdpilot-*.json','lane')):
  for f in sorted(glob.glob(pat)):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher' or o['destination']>5: continue
        E=[e for e in L if e['order']==n]; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
        if not lo or not op: continue
        part=collections.Counter(ap[oi==n]).most_common(1)[0][0]; a=adr[part]; pb=m.body(part).id
        i0=int(np.argmin(abs(tm-lo[0]['simtime']))); i1=int(np.argmin(abs(tm-op[0]['simtime'])))
        cen=C.world('target',C.cell('target',o['destination']-1))
        if np.abs((Q[i1,a:a+3]-cen)).max()>.1: continue
        def hand(i,q=None):
            d.qpos[:]=Q[i] if q is None else q; mujoco.mj_kinematics(m,d); return C.local('target',d.site_xpos[sid].copy())
        h0,h1=hand(i0),hand(i1)
        q4=Q[i0].copy(); q4[:7]=lo[0]['base']; hs0=hand(i0,q4)
        pel=lambda i: np.mean([C.local('target',Q[j,:3])[1] for j in range(max(0,i-10),min(len(Q),i+10))])
        first=None
        for i in range(i0,i1+1):
            d.qpos[:]=Q[i]; mujoco.mj_forward(m,d)
            if any((m.geom_bodyid[c.geom1]==pb and 'dunnage' in m.geom(c.geom2).name) or (m.geom_bodyid[c.geom2]==pb and 'dunnage' in m.geom(c.geom1).name) for c in d.contact[:d.ncon]):
                first=float(tm[i]-tm[i0]); break
        rows.append(dict(kind=kind,run=run,order=n,dest=o['destination'],acc=bool(o['accepted']),dh=(h1[1]-h0[1])*1000,dp=(pel(i1)-pel(i0))*1000,
                         s0=(hs0[1]-h0[1])*1000,contact=first,dur=float(tm[i1]-tm[i0]),h1goal=(h1[1]-op[0]['place'][1])*1000))
json.dump(rows,open('perplace.json','w'),indent=0)
A=np.array([[r['dh'],r['dp'],r['s0']] for r in rows]); X=np.c_[A[:,1:],np.ones(len(A))]; c=np.linalg.lstsq(X,A[:,0],rcond=None)[0]; res=A[:,0]-X@c
print('n=%d: hand lateral change ~ %.3f x pelvis change (stride-avg) + %.3f x sensed-minus-true at lowering start + %.1f; R2 %.2f'%(len(A),*c,1-res.var()/A[:,0].var()))
for k in (1,2): cc=np.corrcoef(A[:,0],A[:,k])[0,1]; print('  corr with',['','pelvis','sensed-true'][k],'%.2f'%cc)
for kind in ('order','lane'):
    for acc in (True,False):
        S=[r for r in rows if r['kind']==kind and r['acc']==acc and r['dest'] in (1,3)]
        if S: print(kind,'D1/3','seated' if acc else 'lost',len(S),'first plate contact after lowering start (s): median %s; touched before open %d/%d; lowering->open %.2f s'%(np.median([r['contact'] for r in S if r['contact'] is not None]) if any(r['contact'] is not None for r in S) else '-',sum(r['contact'] is not None for r in S),len(S),np.median([r['dur'] for r in S])))
