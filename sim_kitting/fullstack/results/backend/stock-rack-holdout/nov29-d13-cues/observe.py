"""Read head RGB-D and actuator encoders only. Physics event labels are joined separately."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_labels import PrintedPartReader

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def series(run):
    work=json.loads((run/'work-order.json').read_text())
    source=int(run.name.rsplit('s',1)[1]);take=range(400+(source-1)*5,400+source*5)
    calibration=run/'robot-calibration.xml'
    m=mujoco.MjModel.from_xml_path(str(calibration));d=mujoco.MjData(m)
    qidx=m.jnt_qposadr[m.actuator_trnid[:,0]]
    fingers=[int(i) for i in range(m.nu) if m.actuator(i).name.startswith('right_hand_')]
    thumbs=[i for i in fingers if 'thumb' in m.actuator(i).name]
    opposition=[i for i in fingers if i not in thumbs]
    pads=[m.geom(x).id for x in ('pad_thumb','pad_index','pad_middle')]
    cam=m.camera('g1_head_rgb').id
    detector=PrintedPartReader().detector
    bus_path=run/'robot-bus.npz';exfile=run/'sensors/exposures.json'
    with np.load(bus_path) as f:b={k:f[k] for k in f.files}
    ex={float(row['t']):row for row in json.loads(exfile.read_text()) if row['camera']=='head'}
    rows=[]
    for i,t in enumerate(b['time']):
        if b['head'][i]<0:continue
        row=ex[float(b['head'][i])]
        rgb=cv2.cvtColor(cv2.imread(str(run/'sensors'/row['rgb'])),cv2.COLOR_BGR2RGB)
        with np.load(run/'sensors'/row['depth']) as data:depth=data['depth']
        assert hashlib.sha256(rgb.tobytes()).hexdigest()==row['rgb_sha256'] and hashlib.sha256(depth.tobytes()).hexdigest()==row['depth_sha256']
        h,w=rgb.shape[:2]; f=.5*h/np.tan(np.deg2rad(row['fovy'])/2)
        d.qpos[qidx]=b['position'][i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_camlight(m,d)
        axis=d.cam_xmat[cam].reshape(3,3)
        center=(d.geom_xpos[pads[0]]+(d.geom_xpos[pads[1]]+d.geom_xpos[pads[2]])/2)/2
        camera=(center-d.cam_xpos[cam])@axis;center_cam=camera*np.array([1,-1,-1])
        uv=[center_cam[0]*f/center_cam[2]+(w-1)/2,center_cam[1]*f/center_cam[2]+(h-1)/2]
        quads,ids,_=detector.detectMarkers(rgb)
        markers=[]
        for q,tag in zip(quads,ids.flat if ids is not None else ()):
            if int(tag) not in take:continue
            u,v=np.mean(q.reshape(4,2),axis=0); col,lin=round(float(u)),round(float(v))
            patch=depth[max(0,lin-1):lin+2,max(0,col-1):col+2]
            val=patch[np.isfinite(patch)&(patch>0)]
            if not len(val):continue
            z=float(np.median(val));p=np.array([(u-(w-1)/2)*z/f,(v-(h-1)/2)*z/f,z])
            markers.append([int(tag),round(float(np.linalg.norm(p-center_cam))*1000,1),round(float(p[1]-center_cam[1])*1000,1),round(z,3)])
        j=max(0,i-1);eff=b['kp'][j]*(b['command'][j]-b['position'][i])-b['kd'][j]*b['velocity'][i]
        rows.append(dict(t=round(float(t),3),phase=str(b['phase'][i]),head=row['rgb'],ids=markers,
            grip_uv=[round(float(x),1) for x in uv],inside=bool(0<=uv[0]<w and 0<=uv[1]<h and center_cam[2]>0),
            dt_full=float(b['time'][j]),thumb_eff=float(np.linalg.norm(eff[thumbs])),finger_eff=float(np.linalg.norm(eff[opposition])),
            thumb_gap_mm=round(float(min(np.linalg.norm(d.geom_xpos[pads[0]]-d.geom_xpos[x]) for x in pads[1:]))*1000,2),
            aperture=[round(float(x),4) for x in b['position'][i,fingers]],cmd=[round(float(x),4) for x in b['command'][j,fingers]]))
    return dict(run=run.name,bus_sha256=sha(bus_path),exposure_manifest_sha256=sha(exfile),calibration_sha256=sha(calibration),
        order_sha256=sha(run/'work-order.json'),n_motor=len(b['time']),n_images=len(rows),measurements=rows)
if __name__=='__main__':
    cv2.setNumThreads(1)
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('runs',nargs='+');args=p.parse_args()
    for key in args.runs:
        out=Path(__file__).resolve().parent/(key+'-observations.json')
        tmp=out.with_suffix('.tmp');tmp.write_text(json.dumps(series(args.root/key),separators=(',',':')));tmp.replace(out)
        print(key,flush=True)
