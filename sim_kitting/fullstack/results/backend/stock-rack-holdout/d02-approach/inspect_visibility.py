"""Offline optical scoring: project the saved physical tag corners after control has stopped."""
from pathlib import Path
import sys,json
import cv2,numpy as np,mujoco
from sim_kitting.fullstack.onboard_labels import PrintedPartReader,_faces,_face_corners
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_vision import OPTICAL_FROM_GL
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
folder=HERE/'results/onboard'/sys.argv[1];photos=folder/'sensors'
record=json.loads((folder/'onboard-score.json').read_text());events=record['provenance']['vision']['events']
start=next((r['t'] for r in events if r.get('event')=='stock_pillar_reinspect_outside'),None)
if start is None: raise SystemExit('No inspection phase in this run.')
tr=np.load(folder/'trajectory.npz');m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
labels={405+n:_face_corners(face) for n,face in enumerate(_faces('lh_upper_b_pillar'))}
part=m.body('part_02').id;detector=PrintedPartReader().detector; rows=[]
for info in json.loads((photos/'exposures.json').read_text()):
    if info['camera']!='head' or info['t']<start-3.5:continue
    frame=camera_frame(photos,info); K=frame.intrinsics();h,w=frame.rgb.shape[:2]
    corners,ids,_=detector.detectMarkers(frame.rgb)
    decoded=sorted(set(ids.flat)&set(labels)) if ids is not None else []
    i=int(np.argmin(abs(tr['time']-info['t'])));d.qpos[:]=tr['qpos'][i];mujoco.mj_kinematics(m,d);mujoco.mj_camlight(m,d)
    head=d.cam('g1_head_rgb')
    opt=head.xmat.reshape(3,3)@OPTICAL_FROM_GL;R=d.xmat[part].reshape(3,3)
    center=opt.T@(d.xpos[part]-head.xpos)
    if center[2]<=0:continue
    cp=(K@center);cp=cp[:2]/cp[2]
    parts=[]
    for num, cr in labels.items():
        xyz=(d.xpos[part]+cr@R.T-head.xpos)@opt
        if np.min(xyz[:,2])<=0:continue
        px=(xyz@K.T);px=px[:,:2]/px[:,2:]
        if not np.all((px[:,0]>=0)&(px[:,0]<w)&(px[:,1]>=0)&(px[:,1]<h)):continue
        n=np.cross(xyz[1]-xyz[0],xyz[3]-xyz[0]);n/=np.linalg.norm(n)
        c=xyz.mean(axis=0);facing=float(n@c/np.linalg.norm(c))
        x,y=np.rint(px.mean(axis=0)).astype(int);z=frame.depth[y,x]
        parts.append(dict(mark=num,facing_round=round(facing,2),projected_px=round(float(cv2.contourArea(px.astype('float32'))),1),
            front_depth_mm=None if not np.isfinite(z) else round(1000*(c[2]-float(z)),1)))
    rows.append(dict(t=round(float(info['t']),3),decoded=list(map(int,decoded)),image_px=[w,h],part_center_px=np.rint(cp).astype(int).tolist(),projected_markers=parts))
out=Path(__file__).with_name(folder.name+'-head-visibility.json')
out.write_text(json.dumps(dict(scope='Ground truth used only after terminal control to explain recorded images',run=folder.name,reinspect=start,exposures=rows),indent=2))
before=[r for r in rows if r['t']<start and r['decoded']]
after=[r for r in rows if r['t']>=start]
print('At inspection',len(after),'read:',sum(bool(r['decoded']) for r in after),'projected any whole marker:',sum(bool(r['projected_markers']) for r in after),'last visible:',before[-1:] ,'terminal:',after[-1:])
