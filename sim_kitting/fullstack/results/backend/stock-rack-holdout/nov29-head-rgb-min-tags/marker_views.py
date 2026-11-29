"""Re-render both layouts at one saved head pose; this diagnostic is outside control."""
from pathlib import Path
from hashlib import sha256
import json
import cv2
import mujoco
import numpy as np
from PIL import Image,ImageOps,ImageDraw,ImageFont
from sim_kitting.fullstack.onboard_vision import OnboardImager
from sim_kitting.fullstack.navigation import TAG_FAMILY
p=Path(__file__).resolve().parent
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
r=json.loads((p/'4219627971.json').read_text())
proof=r['control']['largest_floor_exposure'];source=runs/r['control']['run'];raw_file=source/'sensors'/proof['frame']
raw=np.asarray(Image.open(raw_file).convert('RGB'))
det=cv2.aruco.ArucoDetector(TAG_FAMILY,cv2.aruco.DetectorParameters())
floor={118,119,120,121}
def detect(image):
    c,m,_=det.detectMarkers(cv2.cvtColor(image,cv2.COLOR_RGB2GRAY))
    return {int(i):np.asarray(pts[0]) for pts,i in zip(c,m.flatten())} if m is not None else {}
result={'source_run':source.name,'source_frame':proof,'pixel_sha256':sha256(raw.tobytes()).hexdigest(),'location':'Outside the controller; diagnostic rendering only. Both layouts use one replayed body state from the 49-marker run.'}
with np.load(source/'trajectory.npz') as tr:
    i=int(np.argmin(np.abs(tr['time']-proof['t'])));assert abs(float(tr['time'][i])-proof['t'])<1e-4
    pos=tr['qpos'][i];vel=tr['qvel'][i];result['qpos_sha256']=sha256(pos.tobytes()).hexdigest()
images=[]; poses=[]
for arm,count in [('control',49),('candidate',45)]:
    model=mujoco.MjModel.from_xml_path(str(runs/r[arm]['run']/'scene.xml'))
    d=mujoco.MjData(model);d.qpos[:]=pos;d.qvel[:]=vel;mujoco.mj_forward(model,d)
    imager=OnboardImager(model,'head-rgb')
    rgb=imager.capture(d).rgb.copy();imager.close()
    cam=d.camera('g1_head_rgb');poses.append(np.r_[cam.xpos.ravel(),cam.xmat.ravel()]);ids=detect(rgb)
    result[arm]={'rendered_ids':sorted(ids),'floor_ids_seen':sorted(floor&set(ids)),'sha256':sha256(rgb.tobytes()).hexdigest()}
    images.append(rgb)
assert np.max(np.abs(poses[0]-poses[1]))<1e-9
result['pose_world_from_head']=poses[0].tolist()
assert floor&set(detect(images[0])) and not floor&set(detect(images[1]))
result['mean_pixel_error_render_vs_recording_0_255']=float(np.abs(raw.astype(float)-images[0]).mean())
W,H=1484,487
out=Image.new('RGB',(W,H),'#f5f6f2');draw=ImageDraw.Draw(out)
font=lambda sz,b=False:ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if b else '')+'.ttf',sz)
draw.text((22,12),'What changes when we remove the four floor tags?',font=font(34,True),fill='#102b21')
for j,(name,img) in enumerate(zip(['49 fixed tags · Floor tags 119 and 120 visible','45 fixed tags · Floor tags removed'],images)):
    x=20+j*735; draw.text((x,70),name,font=font(24,True),fill='#172520')
    picture=Image.fromarray(img);picture=ImageOps.contain(picture,(709,326),Image.Resampling.LANCZOS);out.paste(picture,(x,112))
draw.text((22,451),'Same G1 head-camera pose, 18.70 s into the D08 reference trial. Both panels replay the recorded physical state.',font=font(20),fill='#41554a')
out.save(p/'marker-views.jpg',quality=91,subsampling=0)
result['sheet_sha256']=sha256((p/'marker-views.jpg').read_bytes()).hexdigest()
(p/'marker-views.json').write_text(json.dumps(result,indent=2)+'\n')
