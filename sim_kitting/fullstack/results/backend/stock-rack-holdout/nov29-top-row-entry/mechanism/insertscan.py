"""Offline: can the rear-corner rack camera measure the part while it is still held, during insert and lower?
Renders the installed rack camera from recorded plant states of stock-rackcam3-dl pilots and runs the controller's
part locator, seeded with the seat pose (what the controller knows), then compares with plant truth. Also counts
contacts with any camera housing over the whole run. Diagnostic only."""
import json,math,glob,os,collections
import numpy as np, mujoco
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_vision import OnboardVision, CameraFrame, sensor_scene_options
from sim_kitting.fullstack import onboard_rack_camera as rack
register_nissan_parts(); A=rz(YAW['target'])
def ang(A_,B): return math.degrees(math.acos(np.clip((np.trace(A_.T@B)-1)/2,-1,1)))
vision=OnboardVision()
for f in sorted(glob.glob('/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-rackcam3-dl-pilot-*')):
    if not os.path.exists(f+'/onboard-score.json'): continue
    s=json.load(open(f+'/onboard-score.json')); o=s['by_order'][0]; slot=o['destination']-1
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); ph=[str(v) for v in tr['phase']]
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); body=m.body(str(tr['active_part'][0])).id
    hc=collections.Counter()
    for i in range(0,len(ph),5):
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_forward(m,d)
        for k in d.contact[:d.ncon]:
            if k.dist<=0 and ('housing' in m.geom(k.geom1).name or 'housing' in m.geom(k.geom2).name): hc[ph[i]]+=1
    line='== S%s %s D%02d seated %d | housing contacts %s'%(f[-2:],o['family'][:9],slot+1,s['accepted'],dict(hc) or 'none')
    if 'insert' not in ph: print(line); continue
    seat,R=target_point(m,body,slot,o['family']); e,Rc=rack.pose(slot,o['family']); ren=mujoco.Renderer(m,rack.HEIGHT,rack.WIDTH); out=[]
    idx=[i for i,p in enumerate(ph) if p in ('insert','lower')]
    for i in idx[::max(1,len(idx)//10)]:
        d.qpos[:]=tr['qpos'][i]; mujoco.mj_forward(m,d)
        ren.update_scene(d,camera=rack.name(slot),scene_option=sensor_scene_options()); rgb=ren.render().copy(); ren.enable_depth_rendering(); z=ren.render().copy(); ren.disable_depth_rendering()
        depth=np.where((z>=rack.DEPTH_RANGE[0])&(z<=rack.DEPTH_RANGE[1]),np.rint(1000*z)*.001,np.nan).astype(np.float32)
        truth=d.xpos[body].copy(); Rt=d.xmat[body].reshape(3,3)
        off=1000*(A.T@(truth-seat))
        pose=vision.locate_part(CameraFrame(rgb,depth,rack.VERTICAL_FOV_DEG,'r',float(tr['time'][i])),e,Rc,o['family'],seat,R)
        out.append('%s x%+4.0f z%+3.0f: %s'%(ph[i][:3],off[0],off[2],'-' if pose is None else '%.0fmm/%.0f°'%(1000*np.linalg.norm(pose[0]-truth),ang(pose[1],Rt))))
    ren.close(); print(line); print('     '+' | '.join(out))
