"""(a) fellD: where was the part relative to its assigned pocket when the hand opened?
   (b) S11 pillar: in-hand movement (position and rotation, wrist frame) at the end of inspect_load, ok vs not ok. Scorer-side."""
import json,sys,os,collections,numpy as np,mujoco
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
ns={}; exec(open('table.py').read().split("def coh(r)")[0].replace("rows=json.load(open('all.json'))","rows=[]"),ns); cat=ns['cat']
rows=[r for r in json.load(open('all.json')) if r['run'].split('-')[2] in ('fi','gh') and r['attempted']]
want=[r for r in rows if cat(r)=='fell_at_destination' or r['source']==11]
byrun=collections.defaultdict(list)
for r in want: byrun[r['run']].append(r)
A=[];B=[]
def quat2mat(qq):
    m=np.zeros(9); mujoco.mju_quat2Mat(m,qq); return m.reshape(3,3)
for run,rs in byrun.items():
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m)
    q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; hb=m.body('right_wrist_yaw_link').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    for r in rs:
        a=adr[r['part']]; idx=np.where(oi==r['n'])[0]; P=ph[idx]
        if cat(r)=='fell_at_destination':
            w=np.where(P=='open')[0]
            if not len(w): A.append((r,None)); continue
            i=idx[w[0]]; p=C.local('target',q[i,a:a+3]); c=C.cell('target',r['destination']-1)
            # pocket volume: mouth .273..rear .64 in x, +-pitch/2 in y, shelf..shelf+height in z
            inside=(.273<p[0]<.64) and abs(p[1]-c[1])<C.PITCH['target']/2 and (c[2]-.01<p[2]<c[2]+C.HEIGHT['target'])
            A.append((r,dict(inside=bool(inside),dx=round(float(p[0]-.273),3),dy=round(float(p[1]-c[1]),3),dz=round(float(p[2]-c[2]),3))))
        if r['source']==11:
            def rel(i):
                d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); Rw=d.xmat[hb].reshape(3,3)
                return Rw.T@(q[i,a:a+3]-d.xpos[hb]), Rw.T@quat2mat(q[i,a+3:a+7])
            w0=np.where(P=='close')[0]; w1=np.where(np.isin(P,('inspect_load','carry')))[0]
            if not len(w0) or not len(w1): continue
            p0,R0=rel(idx[w0[-1]]); 
            # end of the first inspect_load (or 3.0 s into carry when inspect_load absent)
            wi=np.where(P=='inspect_load')[0]; i1=idx[wi[-1]] if len(wi) else idx[w1[0]]
            p1,R1=rel(i1); ang=np.degrees(np.arccos(np.clip((np.trace(R0.T@R1)-1)/2,-1,1)))
            B.append(dict(run=run.split('-')[2]+'-'+run.split('-')[3],ok=cat(r),move_mm=round(float(np.linalg.norm(p1-p0)*1000)),rot_deg=round(float(ang),1),had_inspect=bool(len(wi))))
print('(a) fell at destination: part inside its assigned pocket at the first hand-open tick')
c=collections.Counter((r['family'][:6],x['inside'] if x else 'no open phase') for r,x in A); print(dict(c))
for r,x in A[:60]:
    if x and not x['inside']: print('   outside:',r['family'][:6],'D%02d'%r['destination'],x)
print('(b) S11 pillar, wrist frame, from hand close to end of the load inspection')
for b in sorted(B,key=lambda b:(b['ok'],b['move_mm'])): print('  ',b)
