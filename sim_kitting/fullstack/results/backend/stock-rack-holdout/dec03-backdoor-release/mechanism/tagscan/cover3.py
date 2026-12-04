"""Which placed parts hide the signs, in fix error (scorer-side, offline): at every third control tick of top-row
lowering and hand-open, render the head camera with (a) the recorded state, (b) top-row parts already placed removed,
(c) middle- and bottom-row parts removed, (d) all placed parts removed; run the robot's localize with the surveyed map
and the TRUE pelvis attitude at every instant (variant of cover2.py); also list contacts between the held door or the
robot's right hand and any other part. Usage: cover2.py <run> <fixatt.json> <out.json>"""
import sys, json, collections
import numpy as np, mujoco
from sim_kitting.fullstack import compact_cell as C, onboard_vision as V
from sim_kitting.fullstack.head_camera import NAME, WIDTH, HEIGHT, sensor_scene_options
run,fa,outp=sys.argv[1:4]
m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m); rnd=mujoco.Renderer(m,HEIGHT,WIDTH); opt=sensor_scene_options()
vis=V.OnboardVision(); surv=V.surveyed_tag_corners(); fovy=float(m.camera(NAME).fovy[0])
free={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
robot=min(free.values()); pb=m.jnt_bodyid[0]
partbody={m.body(n).id:n for n,a in free.items() if a!=robot}
def robot_root(b):
    while b and b!=pb and m.body_parentid[b]!=0: b=m.body_parentid[b]
    return b
hand_bodies={b for b in range(m.nbody) if 'right_hand' in m.body(b).name or 'right_wrist' in m.body(b).name}
att=json.load(open(fa))['log']; at_t=np.array([e['t'] for e in att])
sc=json.load(open(run+'/onboard-score.json')); t=np.load(run+'/trajectory.npz',allow_pickle=True)
tm=t['time']; Q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; ap=np.array([str(v) for v in t['active_part']])
def fix(q,A,i):
    d.qpos[:]=q; mujoco.mj_forward(m,d)
    Rp=d.xmat[pb].reshape(3,3); cam=d.cam(NAME); off=Rp.T@(cam.xpos-d.xpos[pb]); rot=Rp.T@cam.xmat.reshape(3,3)
    rnd.update_scene(d,camera=NAME,scene_option=opt)
    pos,ids=vis.localize(V.CameraFrame(rnd.render(),None,fovy,NAME,float(tm[i])),off,rot,surv,A)
    return dict(ids=ids,err=None if pos is None else (C.local('target',np.r_[pos[:2],0])-C.local('target',np.r_[Q[i,:2],0]))[:2].tolist())
def row_of(name):
    p=Q[-1,free[name]:free[name]+3]; l=C.local('target',p)
    return None if np.linalg.norm(l[:2]-[.40,l[1]])>.35 else int(np.argmin([abs(l[2]-z) for z in (1.123,.873,.623)]))
out=[]
for n,o in enumerate(sc['by_order']):
    if o['destination']>5 or not o['attempted']: continue
    part=collections.Counter(ap[oi==n]).most_common(1)[0][0]
    for i in np.where((oi==n)&np.isin(ph,['lower','open']))[0][::3]:
        rec=dict(order=n,dest=o['destination'],acc=bool(o['accepted']),phase=ph[i],t=float(tm[i]))
        # contacts at the recorded state
        d.qpos[:]=Q[i]; mujoco.mj_forward(m,d); cons=set()
        for c in d.contact[:d.ncon]:
            b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
            for a,b in ((b1,b2),(b2,b1)):
                if (partbody.get(a)==part or a in hand_bodies) and b in partbody and partbody[b]!=part:
                    cons.add(('door' if partbody.get(a)==part else 'hand')+'-'+partbody[b])
        rec['contacts']=sorted(cons)
        j=int(np.argmin(abs(at_t-tm[i])))
        if True:
            d.qpos[:]=Q[i]; mujoco.mj_forward(m,d); A=d.xmat[pb].reshape(3,3).copy()   # true attitude, every instant
            # rows of parts resting in the target rack at this instant
            placed={}
            for nme,a in free.items():
                if a==robot or nme==part: continue
                l=C.local('target',Q[i,a:a+3])
                if .2<l[0]<.75 and abs(l[1])<.6 and .55<l[2]<1.3: placed[nme]=0 if l[2]>1.05 else 1
            for label,drop in (('rec',[]),('no_top',[k for k,v in placed.items() if v==0]),('no_lower',[k for k,v in placed.items() if v==1]),('none',list(placed))):
                q=Q[i].copy()
                for nme in drop: q[free[nme]:free[nme]+3]=[50+free[nme],50,-20]
                rec[label]=fix(q,A,i)
            rec['placed']={'top':sum(v==0 for v in placed.values()),'lower':sum(v==1 for v in placed.values())}
        out.append(rec)
json.dump(dict(run=run,ticks=out),open(outp,'w')); print(run.split('/')[-1],len(out))
