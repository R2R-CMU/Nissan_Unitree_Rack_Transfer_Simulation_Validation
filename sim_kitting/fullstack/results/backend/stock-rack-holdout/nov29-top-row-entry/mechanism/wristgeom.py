import sys,collections,json
import numpy as np, mujoco
f=sys.argv[1]; tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); t=tr['time']
m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); idx=np.where(ph=='insert')[0]; c=collections.Counter(); first={}; where={}
for i in idx[::3]:
    d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
    for k in d.contact[:d.ncon]:
        if k.dist>0: continue
        for a,b in ((k.geom1,k.geom2),(k.geom2,k.geom1)):
            nb=m.body(m.geom_bodyid[a]).name
            if ('wrist' in nb or 'hand' in nb) and m.body(m.body_rootid[m.geom_bodyid[b]]).name!='pelvis' and not m.body(m.geom_bodyid[b]).name.startswith('part_'):
                key=(nb.replace('right_','').replace('_link',''),m.geom(b).name); c[key]+=1; first.setdefault(key,round(float(t[i]-t[idx[0]]),1)); where.setdefault(key,np.round(k.pos,3).tolist())
sc=json.load(open(f+'/onboard-score.json'))['by_order'][0]; print(f[-3:],'D%02d'%sc['destination'],sc['stop'][:22])
for k,v in c.most_common(5): print('   %-18s touches %-28s %3d samples, first %.1f s, at %s'%(*k,v,first[k],where[k]))
