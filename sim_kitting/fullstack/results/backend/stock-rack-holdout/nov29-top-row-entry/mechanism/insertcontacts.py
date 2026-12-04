"""Scorer-side: during the insertion phase of a run, which bodies touch what (ground-truth contacts; diagnosis only)."""
import sys,collections
import numpy as np, mujoco
f=sys.argv[1]; tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); t=tr['time']
m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); idx=np.where(ph=='insert')[0]
c=collections.Counter(); first={}
root=lambda b: m.body(m.body_rootid[b]).name
for i in idx[::5]:
    d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
    for k in d.contact[:d.ncon]:
        if k.dist>0: continue
        b1,b2=m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2]; n1,n2=m.body(b1).name,m.body(b2).name
        if root(b1)==root(b2): continue
        a,b=sorted((n1 if root(b1)=='pelvis' or n1.startswith('part_') else 'RACK:'+n1, n2 if root(b2)=='pelvis' or n2.startswith('part_') else 'RACK:'+n2))
        if 'ankle' in a+b and 'world' in a+b: continue
        act='part_%02d'%int(tr['source_slot'][i]+1) if 'source_slot' in tr.files else ''
        if not (root(b1)=='pelvis' or root(b2)=='pelvis' or act in (n1,n2)): continue
        if {n1,n2}&{act} and (root(b1)=='pelvis' or root(b2)=='pelvis') and ('hand' in n1+n2 or 'wrist' in n1+n2): continue
        c[a,b]+=1; first.setdefault((a,b),t[i]-t[idx[0]])
print(f.split('pilot-')[1],'insert ticks sampled',len(idx[::5]),'pelvis advance during insert %.3f m'%np.linalg.norm(q[idx[-1],:2]-q[idx[0],:2]))
for k,v in c.most_common(8): print('  %-34s x %-34s %4d samples, first at %.1f s'%(*k,v,first[k]))
