"""Build a comparison from original robot exposures at startup on the same seed."""
import hashlib,json
from pathlib import Path
import cv2
from PIL import Image,ImageDraw,ImageFont
from sim_kitting.fullstack.navigation import TAG_FAMILY
from run import study,cfg,folder
def fmt(p):return json.loads(p.read_text())
def font(sz,b=False):
    name='/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if b else '')+'.ttf'
    return ImageFont.truetype(name,sz)
arms=('control','reduced','zero');names=('13 rack markers','8 rack markers','No rack markers')
case=cfg['cases'][0];sd={}
det=cv2.aruco.ArucoDetector(TAG_FAMILY,cv2.aruco.DetectorParameters())
for arm in arms:
    run=folder(arm,case);root=run/'sensors';rows=fmt(root/'exposures.json')
    sd[arm]=(run,root,{r['t']:r for r in rows})
common=set.intersection(*(set(m) for _,_,m in sd.values()))
ts=min(common); info=[]
out=Image.new('RGB',(1260,348),'#f7f8f6');draw=ImageDraw.Draw(out)
draw.text((16,14),'What the G1 sees before it starts',font=font(26,True),fill='#152c32')
draw.text((16,51),f'Identical D08 start   |   G1 head RGB at {ts:.3f} s   |   Original camera frames',font=font(16),fill='#385158')
for i,(arm,label) in enumerate(zip(arms,names)):
    r,root,m=sd[arm];ex=m[ts];img=Image.open(root/ex['rgb']).convert('RGB');assert hashlib.sha256(img.tobytes()).hexdigest()==ex['rgb_sha256']
    rgb=cv2.imread(str(root/ex['rgb']));_,nums,_=det.detectMarkers(cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY))
    ids=sorted(int(k) for k in nums.flatten()) if nums is not None else []
    img.thumbnail((400,224),Image.Resampling.LANCZOS);x=16+414*i;y=87;out.paste(img,(x,y))
    draw.text((x,y+img.height+6),label,font=font(18,True),fill='#152c32')
    info.append(dict(layout=label,run=r.name,frame=ex['rgb'],time_s=ts,rgb_sha256=ex['rgb_sha256'],decoded_ids=ids))
out.save(study/'head-views.jpg',quality=92)
(study/'head-views.json').write_text(json.dumps(dict(grasp_geometry='right G1 Dex3',seed=case['seed'],annotations='Labels outside the original images; no image overlays',frames=info),indent=2)+'\n')
