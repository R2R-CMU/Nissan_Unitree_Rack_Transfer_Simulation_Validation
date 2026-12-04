"""Early-ended orders: did the robot touch a part lying on the floor before the order ended? Scorer-side."""
import json,sys,os,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
runs=sorted(set(r['run'] for r in json.load(open('all.json'))))
for run in runs:
    sc=json.load(open(R+run+'/onboard-score.json'))
    if run.split('-')[2] not in ('fi','gh'): continue
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m)
    q=t['qpos']; tm=t['time']; ph=np.array([str(v) for v in t['phase']])
    pel=m.body('pelvis').id
    def isrobot(b):
        while b>0:
            if b==pel: return True
            b=m.body_parentid[b]
        return False
    parts={m.jnt_bodyid[j]:m.body(m.jnt_bodyid[j]).name for j in range(m.njnt) if m.jnt_type[j]==0 and m.body(m.jnt_bodyid[j]).name.startswith('part')}
    hits=[]
    for i in range(0,len(q),10):
        d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); mujoco.mj_collision(m,d)
        for k in d.contact[:d.ncon]:
            ba,bb=m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2]
            for x,y in ((ba,bb),(bb,ba)):
                if x in parts and isrobot(y) and d.xpos[x][2]<.3 and 'hand' not in m.body(y).name:
                    hits.append((round(float(tm[i]),1),parts[x],m.body(y).name,ph[i]))
    ab=np.where(ph=='abandon_part')[0]
    gap=float(tm[-1]-tm[ab[-1]]) if len(ab) else None
    early=sc['attempted']<15
    print('%s %s early=%d contacts=%d first=%s gap_last_abandon_to_end=%s stop=%s'%(run.split('-')[2],run.split('-')[3],early,len(hits),hits[0][0] if hits else None,None if gap is None else round(gap,1),sc['stop']))
