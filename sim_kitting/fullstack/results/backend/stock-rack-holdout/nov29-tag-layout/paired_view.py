"""Optical audit using identical robot and part poses from a recorded, original-rack trial."""
from pathlib import Path
import json
import cv2
import numpy as np
import mujoco
from sim_kitting.fullstack.onboard_vision import OnboardImager
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from verify_layout import missing_ids,category

def detections(detector, image):
    corners,ids,_=detector.detectMarkers(image)
    if ids is None:return {}
    return {int(i):c.reshape(4,2) for i,c in zip(ids.flat,corners)}

def main():
    root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
    full=root/'stock-pilot-am-3142304106-head-rgbd-s01'
    sparse=root/'stock-tags94-ba-3142304106-head-rgbd-s01'
    detector=PrintedPartReader().detector
    candidate=None;photos=full/'sensors';missing=missing_ids()
    for row in json.loads((photos/'exposures.json').read_text()):
        image=cv2.imread(str(photos/row['rgb']))
        corners=detections(detector,image)
        absent={k:v for k,v in corners.items() if k in missing}
        if {'pocket','workpiece_serial'} != {category(k) for k in absent}:continue
        quality=min(max(cv2.contourArea(v) for k,v in absent.items() if category(k)==kind)
                    for kind in ('pocket','workpiece_serial'))
        if candidate is None or quality>candidate[0]:candidate=quality,row
    assert candidate
    t=candidate[1]['t'];tr=np.load(full/'trajectory.npz');i=np.argmin(abs(tr['time']-t))
    results=[];images=[]
    for folder in (full,sparse):
        m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
        d.qpos[:]=tr['qpos'][i];d.time=tr['time'][i];mujoco.mj_forward(m,d)
        imager=OnboardImager(m,'head-rgbd');frame=imager.capture(d,'head');imager.close()
        corners=detections(detector,frame.rgb);images.append(cv2.cvtColor(frame.rgb,cv2.COLOR_RGB2BGR))
        results.append(dict(scene=folder.name,ids=sorted(corners),removed_visible=sorted(missing&set(corners))))
    assert {category(k) for k in results[0]['removed_visible']}=={'pocket','workpiece_serial'} and not results[1]['removed_visible']
    stack=[]
    for title,image in zip(('136 AprilTags','94 AprilTags'),images):
        panel=cv2.copyMakeBorder(image,36,0,0,0,cv2.BORDER_CONSTANT,value=(25,25,25))
        cv2.putText(panel,title,(12,25),cv2.FONT_HERSHEY_SIMPLEX,.67,(255,255,255),1,cv2.LINE_AA);stack.append(panel)
    study=Path(__file__).resolve().parent
    cv2.imwrite(str(study/'paired-head-view.png'),np.hstack(stack))
    (study/'paired-optical-audit.json').write_text(json.dumps(dict(
         note='Independent matched-pose render from identical recorded body and free-part configuration; not an additional robot order.',
         reference_time_s=t,physical_state_time_s=float(d.time),views=results),indent=2))
    print(results,flush=True)
if __name__=='__main__':main()
