"""Render grasps right after closing (before release): 3 views each, to see where the hand touches the trim."""
import os,sys; os.environ.setdefault('MUJOCO_GL','osmesa')
import numpy as np,mujoco,candidates as C,validate as V
from PIL import Image
v=C.load('trim_s1.00'); S=C.stable_poses(v); lab=V.Lab('trim_s1.00',table=False)
src=sys.argv[1]; idx=[int(x) for x in sys.argv[2].split(',')]; posture=sys.argv[3]
cs=C.own(v,n_points=30,angles=8,seed=0) if src=='own' else C.ggx_palm('ggx/trim_g1_s1.npz')
snap={}
orig=V.mujoco.mj_step
for k in idx:
    c=cs[k]; state={}
    def step(m,d,state=state):
        orig(m,d)
        if d.eq_active[m.equality('hold').id] and 'pending' in state: pass
    # capture at release: patch eq_active toggle by checking the weld solref ramp start
    m=lab.build(S[0][0]); d=mujoco.MjData(m)
    frames=[]
    def step2(mm,dd):
        orig(mm,dd)
        if dd.eq_active[mm.equality('hold').id] and mm.eq_solref[mm.equality('hold').id][0]>.0051 and not frames:
            frames.append(dd.qpos.copy())
    V.mujoco.mj_step=step2
    r=V.trial(lab,S[0][0],c['T'],posture=posture,wrist=(src!='own'),open_approach=(src!='own'))
    V.mujoco.mj_step=orig
    print(k,r.get('why'),r.get('failed_at'))
    if not frames: continue
    m=lab.build(S[0][0]); d=mujoco.MjData(m); d.qpos[:]=frames[0]; mujoco.mj_forward(m,d)
    rd=mujoco.Renderer(m,360,480); imgs=[]
    w=d.xpos[m.body('right_wrist_yaw_link').id]; R=d.xmat[m.body('right_wrist_yaw_link').id].reshape(3,3)
    target=w+R@np.array([.12,.04,0])
    for az,el in ((0,-20),(90,-20),(200,-60)):
        cam=mujoco.MjvCamera(); cam.lookat[:]=target; cam.distance=.32; cam.azimuth=az; cam.elevation=el
        opt=mujoco.MjvOption(); opt.geomgroup[:]=1
        rd.update_scene(d,cam,opt); imgs.append(rd.render())
    Image.fromarray(np.concatenate(imgs,1)).save(f'render_{src}_{posture}_{k}.png')
