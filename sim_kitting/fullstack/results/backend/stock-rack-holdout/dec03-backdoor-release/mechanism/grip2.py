"""Door relative to the TRUE hand (grasp site), rack frame, at the start of insert, start of lower, and first tick of
open; plus true hand relative to its goal (place+3 mm) at open. Scorer-side. Usage: grip2.py <stall glob> <out.json>"""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for f in sorted(glob.glob(sys.argv[1])):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    adr={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher' or o['destination']>5: continue
        E=[e for e in L if e['order']==n]; first={}
        for e in E: first.setdefault(e['phase'],e)
        if 'open' not in first or 'lower' not in first or 'insert' not in first: continue
        part=collections.Counter(ap[oi==n]).most_common(1)[0][0]; a=adr[part]
        rec=dict(run=run,dest=o['destination'],acc=bool(o['accepted']))
        for ph in ('insert','lower','open'):
            e=first[ph]; i=int(np.argmin(abs(tm-e['simtime']))); d.qpos[:]=Q[i]; mujoco.mj_kinematics(m,d)
            h=C.local('target',d.site_xpos[sid]); p=C.local('target',Q[i,a:a+3])
            rec[ph+'_door_minus_hand']=((p-h)*1000).round(1).tolist()
            if ph=='open':
                g=C.local('target',np.array(e['place'])+[0,0,.003]); rec['hand_minus_goal']=((h-g)*1000).round(1).tolist()
                rec['sensed_minus_goal']=((C.local('target',np.array(e['hand']))-g)*1000).round(1).tolist()
        rows.append(rec)
json.dump(rows,open(sys.argv[2],'w'),indent=0); print(len(rows))
