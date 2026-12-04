"""Covering test (scorer-side, offline render): at head-camera instants of top-row lowering and hand-open, detect the
existing signs (a) with the recorded state and (b) with every part except the one being placed moved far away.
Usage: cover.py <run> <out.json>"""
import sys, json, collections
import numpy as np, mujoco, cv2
from sim_kitting.fullstack import onboard_vision as V
from sim_kitting.fullstack.head_camera import NAME, WIDTH, HEIGHT, sensor_scene_options
run=sys.argv[1]; m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m)
det=cv2.aruco.ArucoDetector(V.TAG_FAMILY,cv2.aruco.DetectorParameters())
sc=json.load(open(run+'/onboard-score.json')); t=np.load(run+'/trajectory.npz',allow_pickle=True)
tm=t['time']; Q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; ap=np.array([str(v) for v in t['active_part']])
free={m.body(m.jnt_bodyid[j]).name:int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0}
robot=min(free.values())
r=mujoco.Renderer(m,HEIGHT,WIDTH); opt=sensor_scene_options(); out=[]
def ids(q):
    d.qpos[:]=q; mujoco.mj_forward(m,d); r.update_scene(d,camera=NAME,scene_option=opt)
    _,k,_=det.detectMarkers(r.render()); return sorted(int(v) for v in k.flatten()) if k is not None else []
for n,o in enumerate(sc['by_order']):
    if o['destination']>5 or not o['attempted']: continue
    sel=np.where((oi==n)&np.isin(ph,['lower','open']))[0]
    if not len(sel): continue
    part=collections.Counter(ap[oi==n]).most_common(1)[0][0]
    for i in sel[::3]:
        q2=Q[i].copy()
        for name,a in free.items():
            if a!=robot and name!=part: q2[a:a+3]=[50+a,50,-20]
        out.append(dict(order=n,dest=o['destination'],acc=bool(o['accepted']),phase=ph[i],t=float(tm[i]),rec=ids(Q[i]),clear=ids(q2)))
json.dump(dict(run=run,ticks=out),open(sys.argv[2],'w')); print(run.split('/')[-1],len(out))
