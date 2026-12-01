"""Scorer-side: hand lateral excursion during insert BEFORE the held part first touches any fixture, per cell class,
seated against unseated (rack-fit holdout, control and rack arms)."""
import json,collections
import numpy as np, mujoco
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
A=rz(YAW['target'])
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/nov30-rack-fit-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
p=json.load(open(H+'protocol.json')); g=collections.defaultdict(list)
for arm in ('control','rack'):
    for c in p['cases']:
        f=R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-s{c['source']:02d}"
        s=json.load(open(f+'/onboard-score.json')); o=s['by_order'][0]
        tr=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in tr['phase']]); idx=np.flatnonzero(ph=='insert')
        if len(idx)<40: continue
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); tool=m.site('grasp_center').id; pel=m.body('pelvis').id; body=m.body(str(tr['active_part'][0])).id
        Hh=[];P=[]
        for i in idx[:180]:
            d.qpos[:]=tr['qpos'][i]; mujoco.mj_forward(m,d)
            hit=False
            for k in d.contact[:d.ncon]:
                if k.dist>0: continue
                b1,b2=m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2]
                if body in (b1,b2) and 'target' in m.body(b2 if b1==body else b1).name: hit=True
            if hit: break
            Hh.append((A.T@d.site_xpos[tool])[1]); P.append((A.T@d.xpos[pel])[1])
        if len(Hh)<40: continue
        t=np.arange(len(Hh)); det=lambda v: 1000*(np.array(v)-np.polyval(np.polyfit(t,v,2),t))
        g[arm,o['family'][:9],(o['destination']-1)//5,bool(s['accepted'])].append((np.ptp(det(Hh)),np.ptp(det(P)),len(Hh)*.02))
print('arm family row | seated: n, hand p-p median, pelvis p-p median, window s | unseated: same')
for arm in ('control','rack'):
    for fam in ('lh_upper_','back_door','upper_hat'):
        for row in (0,1,2):
            out=[]
            for se in (True,False):
                a=np.array(g.get((arm,fam,row,se),[])); out.append('n=%d %3.0f %3.0f %.1f'%(len(a),*np.median(a,0)) if len(a) else 'n=0')
            print('  %-7s %-9s %d | %s | %s'%(arm,fam,row,*out))
allS=np.array([v for k,vs in g.items() if k[3] for v in vs]); allU=np.array([v for k,vs in g.items() if not k[3] for v in vs])
print('all cells: seated n=%d hand %.0f pelvis %.0f | unseated n=%d hand %.0f pelvis %.0f'%(len(allS),*np.median(allS,0)[:2],len(allU),*np.median(allU,0)[:2]))
