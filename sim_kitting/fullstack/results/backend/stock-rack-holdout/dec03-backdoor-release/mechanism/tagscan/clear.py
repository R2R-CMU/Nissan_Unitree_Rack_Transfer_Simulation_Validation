"""Clearance of candidate sign posts (scorer-side): add the posts as collision boxes with a 30 mm margin, set every
5th recorded state, and report the closest approach of any robot or part geom to each post, by phase and family.
Usage: clear.py <run> <out.json>"""
import sys, json, collections, xml.etree.ElementTree as ET
import numpy as np, mujoco
from sim_kitting.fullstack import compact_cell as C
POSTS={'p-.3375':(.3375*-1,.027),'p-.1125':(-.1125,.027),'p+.1125':(.1125,.027),'p+.3375':(.3375,.027),'wing':(.68,.03)}
run,outp=sys.argv[1:3]; root=ET.fromstring(open(run+'/scene.xml').read()); body=root.find('worldbody')
yaw=C.YAW['target']
for n,(y,hy) in POSTS.items():
    c=C.world('target',[.257,y,1.01])
    ET.SubElement(body,'geom',name='post_'+n,type='box',pos=' '.join(map(str,c)),size='%g %g .105'%(.004 if n!='wing' else .004,hy) if False else '.004 %g .105'%hy,
                  euler='0 0 %g'%yaw,contype='65535',conaffinity='65535',margin='.03',gap='0',group='3')
m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode')); d=mujoco.MjData(m)
pid={m.geom('post_'+n).id:n for n in POSTS}
free={m.jnt_bodyid[j] for j in range(m.njnt) if m.jnt_type[j]==0}
def root_of(b):
    while b and b not in free: b=m.body_parentid[b]
    return b
robot_root=m.jnt_bodyid[0]
t=np.load(run+'/trajectory.npz',allow_pickle=True); sc=json.load(open(run+'/onboard-score.json'))
Q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']
best=collections.defaultdict(lambda: (1.,None))
for i in range(0,len(Q),5):
    d.qpos[:]=Q[i]; mujoco.mj_forward(m,d)
    for c in d.contact[:d.ncon]:
        for a,b in ((c.geom1,c.geom2),(c.geom2,c.geom1)):
            if a in pid:
                r=root_of(m.geom_bodyid[b])
                if not r: continue
                who='robot:'+m.body(m.geom_bodyid[b]).name if r==robot_root else 'part'
                fam=sc['by_order'][oi[i]]['family'] if 0<=oi[i]<len(sc['by_order']) else '-'
                key=(pid[a],who,str(ph[i]),fam)
                if c.dist<best[key][0]: best[key]=(float(c.dist),float(t['time'][i]))
json.dump([[*k,*v] for k,v in best.items()],open(outp,'w')); print(run.split('/')[-1],len(best))
