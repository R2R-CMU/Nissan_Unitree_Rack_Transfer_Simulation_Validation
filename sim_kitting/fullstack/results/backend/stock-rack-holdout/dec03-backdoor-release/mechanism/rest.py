"""Door contacts with the rack (scorer-side): at the first tick of hand-open, and 0.2 s before, list the target-rack
geoms the door being placed touches, plus the door offset. Usage: rest.py <stall-log glob> <out.json>"""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for f in sorted(glob.glob(sys.argv[1])):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m)
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher' or o['destination']>5: continue
        op=[e for e in L if e['order']==n and e['phase']=='open']
        if not op: continue
        part=collections.Counter(ap[oi==n]).most_common(1)[0][0]; a=adr[part]; pb=m.body(part).id
        cen=C.local('target',C.world('target',C.cell('target',o['destination']-1)))
        rec=dict(run=run,dest=o['destination'],acc=bool(o['accepted']))
        for lab,dt in (('open',0.),('pre',-.2),('post',.3)):
            i=int(np.argmin(abs(tm-(op[0]['simtime']+dt)))); d.qpos[:]=Q[i]; mujoco.mj_forward(m,d)
            touch=set()
            for c in d.contact[:d.ncon]:
                b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
                for x,y,g in ((b1,b2,c.geom2),(b2,b1,c.geom1)):
                    if x==pb and m.body_rootid[y]!=m.body_rootid[m.jnt_bodyid[0]] and y not in [m.body(k).id for k in adr]:
                        nm=m.geom(g).name or m.body(y).name+':'+str(g)
                        touch.add(nm.replace('compact_target_','').replace('target_',''))
            rec[lab]=dict(door=((C.local('target',Q[i,a:a+3])-cen)*1000).round(1).tolist(),touch=sorted(touch))
        rows.append(rec)
json.dump(rows,open(sys.argv[2],'w'),indent=0); print(len(rows))
