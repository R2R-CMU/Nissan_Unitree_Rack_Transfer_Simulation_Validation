"""Offline feasibility (scorer-side, no controller change): add a grid of visual-only test tags on the destination
rack's front plane, set the recorded full state (robot, held part, parts already placed) at head-camera instants during
top-row back-door insert/lower/open, render the head camera exactly as the robot does, and count which grid tags are
detected. Also counts the existing signs detected without the grid (baseline). Usage: scan.py <run> <out.json>"""
import sys, json, collections, xml.etree.ElementTree as ET
import numpy as np, mujoco, cv2
from sim_kitting.fullstack import compact_cell as C, onboard_vision as V
from sim_kitting.fullstack.head_camera import NAME, WIDTH, HEIGHT, sensor_scene_options
TAGDIR='/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh/sim_kitting/fullstack/tags/'
run=sys.argv[1]; xml=open(run+'/scene.xml').read()
YS=np.arange(-.48,.49,.12); ZS=np.arange(.35,1.25,.12); grid={}
k=400
for y in YS:
    for z in ZS:
        grid[k]=(round(float(y),2),round(float(z),2)); k+=1
assert k<=475
root=ET.fromstring(xml); asset,body=root.find('asset'),root.find('worldbody')
right=C.rz(C.YAW['target'])@[0.,-1.,0.]
for tag,(y,z) in grid.items():
    n=f'scan_{tag}'; ET.SubElement(asset,'texture',name=n,type='2d',file=TAGDIR+f'dock_tag_{tag}.png')
    ET.SubElement(asset,'material',name=n,texture=n,emission='.3',specular='0')
    c=C.world('target',[.273-.016,y,z])
    ET.SubElement(body,'geom',name=n,type='plane',pos=' '.join(map(str,c)),xyaxes=' '.join(map(str,[*right,0,0,1])),
                  size='%g %g .001'%(.05*.625,.05*.625),material=n,contype='0',conaffinity='0',group='2')
models={'base':mujoco.MjModel.from_xml_path(run+'/scene.xml')}
import tempfile,os
with tempfile.NamedTemporaryFile('w',suffix='.xml',dir=run if False else None,delete=False) as f:
    f.write(ET.tostring(root,encoding='unicode')); p=f.name
models['grid']=mujoco.MjModel.from_xml_string(open(p).read()); os.unlink(p)
det=cv2.aruco.ArucoDetector(V.TAG_FAMILY,cv2.aruco.DetectorParameters())
sc=json.load(open(run+'/onboard-score.json')); t=np.load(run+'/trajectory.npz',allow_pickle=True)
tm=t['time']; Q=t['qpos']; ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']
out=[]
R={k:mujoco.Renderer(m,HEIGHT,WIDTH) for k,m in models.items()}; D={k:mujoco.MjData(m) for k,m in models.items()}
opt=sensor_scene_options()
for n,o in enumerate(sc['by_order']):
    if o['destination']>5 or not o['attempted']: continue
    idx=np.where((oi==n)&np.isin(ph,['insert','lower','open']))[0][::7]
    for i in idx:
        rec=dict(order=n,dest=o['destination'],acc=bool(o['accepted']),phase=ph[i],t=float(tm[i]))
        for k in models:
            D[k].qpos[:]=Q[i]; mujoco.mj_forward(models[k],D[k]); R[k].update_scene(D[k],camera=NAME,scene_option=opt)
            img=R[k].render(); _,ids,_=det.detectMarkers(img)
            rec[k]=sorted(int(v) for v in ids.flatten()) if ids is not None else []
        out.append(rec)
json.dump(dict(run=run,grid={str(k):v for k,v in grid.items()},ticks=out),open(sys.argv[2],'w'))
print(run.split('/')[-1],len(out))
