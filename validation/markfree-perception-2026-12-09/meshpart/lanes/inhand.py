"""Mesh-copy v box pillar lanes (s11, same seeds): part pose relative to the grasp site at the end of lift and at the
first carry tick; and whether the order's first phases match tick-for-tick."""
import json, glob, os, numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
def rel(run,phase):
    m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m); tr=np.load(run+'/trajectory.npz',allow_pickle=True)
    w=np.where(tr['phase']==phase)[0]
    if not len(w): return None
    i=w[-1]; d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d)
    p=m.body('part_11').id; g=m.site('grasp_center').id; Rg=d.site_xmat[g].reshape(3,3)
    dp=Rg.T@(d.xpos[p]-d.site_xpos[g]); Rr=Rg.T@d.xmat[p].reshape(3,3)
    return np.r_[dp*1000, np.degrees(np.arctan2(Rr[1,0],Rr[0,0])), float(tr['time'][i])]
for s in range(401,413):
    a=f'{R}/stock-meshpillar-gz-s11lane-{s}-head-wrist-rgbd-lane'; b=glob.glob(f'{R}/stock-posture3-gh-s11lane-{s}-head-wrist-rgbd-lane')
    if not b: continue
    for ph in ('lift',):
        x,y=rel(a,ph),rel(b[0],ph)
        print(s,ph,'mesh',None if x is None else x.round(1),'| box',None if y is None else y.round(1))
