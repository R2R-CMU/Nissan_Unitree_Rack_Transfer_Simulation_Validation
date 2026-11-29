"""Build a paired contact sheet from genuine RGB exposures and release-verified Blender films."""
from hashlib import sha256
from io import BytesIO
from pathlib import Path
import json
import subprocess
import sys
from PIL import Image,ImageDraw,ImageFont

study=Path(__file__).resolve().parent
root=Path(sys.argv[1])
out=Image.new('RGB',(1808,828),'#f6f5f1')
draw=ImageDraw.Draw(out)
def font(size,bold=False):return ImageFont.truetype('DejaVuSans'+('-Bold' if bold else '')+'.ttf',size)
def label(x,y,words,size=22,bold=False,color='#1a292c'):
    draw.text((x,y),words,font=font(size,bold),fill=color)
def read(p):return json.loads(p.read_text())
def digest(f):return sha256(f.read_bytes()).hexdigest()
def film(folder,manifest,camera,seconds):
    entry=manifest['views'][camera];p=folder/'recordings-final'/entry['file']
    assert digest(p)==entry['sha256']
    index=round(seconds*25)
    raw=subprocess.check_output(['ffmpeg','-v','error','-threads','1','-ss',f'{index/25:.5f}','-i',p,'-frames:v','1','-f','image2pipe','-c:v','png','pipe:1'])
    im=Image.open(BytesIO(raw)).convert('RGB');assert im.size==(768,486)
    return im.crop((0,0,768,432)),dict(camera=camera,filename='recordings-final/'+p.name,sha256=entry['sha256'],time_s=index/25,frame_index=index,crop_xyxy=[0,0,768,432])
label(38,22,'B-pillar transfer from S08 to D08',40,True)
label(40,81,'The G1 started from the same pose in both simulations. Painted features remained on all parts.',23,color='#4b6062')
columns=['Robot head at pickup','Gripped in the right hand','Between the racks','Released in D08']
cw=426;gap=10;margin=38
for i,h in enumerate(columns):label(margin+i*(cw+gap),132,h,23,True)
panel_info=[]
for j,(cohort,title,final) in enumerate((
        ('stock-noparttag-bb','49 fixed tags on the workcell   /   No printed tags on parts',39.64),
        ('stock-tags94-ba','94 tags   /   Same 49 fixed tags and 45 printed tags on parts',37.4))):
    folder=root/(cohort+'-2081721030-head-rgbd-s08')
    s=read(folder/'onboard-score.json');manifest=read(folder/'recordings-final/film-views.json')
    confirm=read(folder/'recordings-final/film-verified.json');tr=s['provenance']['trajectory_sha256']
    assert manifest['trajectory_sha256']==confirm['trace_sha256']==tr and s['completed_without_help']==1 and s['drops']==0
    y=175+j*310; label(margin,y,title,21,True,'#21625b')
    label(1562,y,f'{s["sim_seconds"]:.2f} s cycle',20,True)
    shot=min(read(folder/'sensors/exposures.json'),key=lambda r:abs(r['t']-6.90))
    image=Image.open(folder/'sensors'/shot['rgb']).convert('RGB')
    assert sha256(image.tobytes()).hexdigest()==shot['rgb_sha256'] and image.size==(640,360)
    scenes=[(image.crop((340,64,628,226)),dict(camera='policy-head',filename='sensors/'+shot['rgb'],sha256_original_rgb=shot['rgb_sha256'],time_s=shot['t'],crop_xyxy=[340,64,628,226]))]
    scenes+=[film(folder,manifest,'grip',14.52),film(folder,manifest,'wide',19.52),film(folder,manifest,'grip',final)]
    for i,(frame,meta) in enumerate(scenes):
        x=margin+i*(cw+gap);out.paste(frame.resize((cw,240),Image.Resampling.LANCZOS),(x,y+38))
        camera=['Head RGB (controller input, cropped)','Hand close-up (observer)','Wide view (observer)','Hand close-up (observer)'][i]
        label(x,y+281,f'{camera}   {meta["time_s"]:.2f} s',16,color='#4b6062')
        panel_info.append(dict(run=folder.name,trajectory_sha256=tr,**meta))
label(margin,795,'The head image is a controller input. The observer views replay the recorded physics. All captions are outside the images.',16,color='#4b6062')
out.save(study/'D08-paired-views.jpg',quality=92,subsampling=0,optimize=True)
(study/'D08-paired-views.json').write_text(json.dumps(dict(seed=2081721030,part='left upper B-pillar',figure='D08-paired-views.jpg',annotation='Only captions outside images; no added crosses or guides. Head exposures are actual controller inputs cropped to the pickup area. Observer cameras replay recorded physics, never feed the controller, and omit the video status bar. All panels scaled to fit.',panels=panel_info),indent=2)+'\n')
