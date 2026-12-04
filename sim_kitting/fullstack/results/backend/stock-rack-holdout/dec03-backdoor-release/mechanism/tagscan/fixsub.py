"""Fix accuracy with a buildable sign subset (scorer-side, offline): at every third control tick of top-row lowering
and hand-open, render the head camera (a) as built and (b) with the subset added, run the robot's own
OnboardVision.localize with the surveyed map (+ subset), the camera pose from joint FK and the odometry attitude the
robot actually used (nearest logged value from the fixatt replay, within 0.15 s), and compare the fix to the true
pelvis position. Usage: fixsub.py <run> <fixatt.json> <out.json>"""
import sys, json, collections, xml.etree.ElementTree as ET
import numpy as np, mujoco
from sim_kitting.fullstack import compact_cell as C, onboard_vision as V
from sim_kitting.fullstack.head_camera import NAME, WIDTH, HEIGHT, sensor_scene_options
TAGDIR='/home/r2r/.claude/jobs/8bea872a/tmp/tagscan/tags/'
SUB={}; k=476
for y in (-.3375,-.1125,.1125,.3375,.68):
    for z in (.93,1.01,1.09): SUB[k]=(y,z); k+=1
SIZE=.05; X=.257
run,fa,outp=sys.argv[1:4]
right=C.rz(C.YAW['target'])@[0.,-1.,0.]; up=np.array([0.,0.,1.])
root=ET.fromstring(open(run+'/scene.xml').read()); asset,body=root.find('asset'),root.find('worldbody')
extra={}
for tag,(y,z) in SUB.items():
    n=f'sub_{tag}'; c=C.world('target',[X,y,z])
    ET.SubElement(asset,'texture',name=n,type='2d',file=TAGDIR+f'dock_tag_{tag}.png')
    ET.SubElement(asset,'material',name=n,texture=n,emission='.3',specular='0')
    ET.SubElement(body,'geom',name=n,type='plane',pos=' '.join(map(str,c)),xyaxes=' '.join(map(str,[*right,0,0,1])),
                  size='%g %g .001'%(SIZE*.625,SIZE*.625),material=n,contype='0',conaffinity='0',group='2')
    extra[tag]=c+.5*SIZE*np.stack([-right+up,right+up,right-up,-right-up])
M={'base':mujoco.MjModel.from_xml_path(run+'/scene.xml'),'sub':mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))}
Dd={k:mujoco.MjData(m) for k,m in M.items()}; Rn={k:mujoco.Renderer(m,HEIGHT,WIDTH) for k,m in M.items()}
surv={'base':V.surveyed_tag_corners()}; surv['sub']={**surv['base'],**extra}
vis=V.OnboardVision(); opt=sensor_scene_options()
att=json.load(open(fa))['log']; at_t=np.array([e['t'] for e in att])
sc=json.load(open(run+'/onboard-score.json')); t=np.load(run+'/trajectory.npz',allow_pickle=True)
tm=t['time']; Q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']
fovy=float(M['base'].camera(NAME).fovy[0]); out=[]
for n,o in enumerate(sc['by_order']):
    if o['destination']>5 or not o['attempted']: continue
    for i in np.where((oi==n)&np.isin(ph,['lower','open']))[0][::3]:
        j=int(np.argmin(abs(at_t-tm[i])))
        if abs(at_t[j]-tm[i])>.15 or att[j]['att'] is None: continue
        A=np.array(att[j]['att']); rec=dict(order=n,dest=o['destination'],acc=bool(o['accepted']),phase=ph[i],t=float(tm[i]))
        for k in M:
            m,d=M[k],Dd[k]; d.qpos[:]=Q[i]; mujoco.mj_forward(m,d)
            pb=m.jnt_bodyid[0]; Rp=d.xmat[pb].reshape(3,3); cam=d.cam(NAME)
            off=Rp.T@(cam.xpos-d.xpos[pb]); rot=Rp.T@cam.xmat.reshape(3,3)
            Rn[k].update_scene(d,camera=NAME,scene_option=opt); rgb=Rn[k].render()
            fr=V.CameraFrame(rgb,None,fovy,NAME,float(tm[i]))
            pos,ids=vis.localize(fr,off,rot,surv[k],A)
            e=None if pos is None else (C.local('target',np.r_[pos[:2],0])-C.local('target',np.r_[Q[i,:2],0]))[:2].tolist()
            rec[k]=dict(ids=ids,err=e)
        out.append(rec)
json.dump(dict(run=run,sub={str(k):v for k,v in SUB.items()},ticks=out),open(outp,'w')); print(run.split('/')[-1],len(out))
