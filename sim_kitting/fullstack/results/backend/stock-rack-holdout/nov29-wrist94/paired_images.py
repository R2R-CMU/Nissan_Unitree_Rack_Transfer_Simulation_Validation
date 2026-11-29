"""Present synchronized head and right-wrist sensor images without superimposed geometry."""
from pathlib import Path
import json
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from sim_kitting.fullstack.onboard_labels import PrintedPartReader

study=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
trial14=root/'stock-tags94-ba-3964273196-head-wrist-rgbd-s14';trial3=root/'stock-tags94-ba-4195496235-head-wrist-rgbd-s03'
cv2.setNumThreads(1);reader=PrintedPartReader().detector

def lookup(trial):
    return {(r['t'],r['camera']):r for r in json.loads((trial/'sensors/exposures.json').read_text())}
frames3=lookup(trial3);frames14=lookup(trial14)
clock14=min((t for t,c in frames14 if c=='wrist'),key=lambda t:abs(t-5.960054))
with np.load(trial3/'robot-bus.npz',allow_pickle=False) as bus:
    extract=set(t for t,p in zip(bus['wrist'],bus['phase']) if p=='extract' and t>=0)
options=[]
for (t,c),row in frames3.items():
    if c!='wrist' or t not in extract:continue
    rgb=cv2.imread(str(trial3/'sensors'/row['rgb']));corners,ids,_=reader.detectMarkers(rgb)
    if ids is None:continue
    area=max((cv2.contourArea(box[0]) for i,box in zip(ids.flat,corners) if i in (410,411,414)),default=0)
    if area:options.append((area,t))
if options:
    _,clock3=max(options)
else:
    raise RuntimeError('No independently readable hatch tag during withdrawal')
rows=[(trial14,frames14,clock14,'B-pillar pickup at S14'),(trial3,frames3,clock3,'Hatch pickup at S03')]
w,h=480,342
board=Image.new('RGB',(w*2+12,2*(h+90)+55),'#f7f8fa');draw=ImageDraw.Draw(board)
large=ImageFont.truetype('DejaVuSans-Bold.ttf',24);small=ImageFont.truetype('DejaVuSans.ttf',20)
for i,name in enumerate(('G1 head camera','Right wrist camera')):draw.text((12+i*(w+12),9),name,font=large,fill='#152535')
receipt={}
for j,(trial,frames,t,label) in enumerate(rows):
    receipt[trial.name]={'time_s':t}
    for i,c in enumerate(('head','wrist')):
        row=frames[t,c];im=Image.open(trial/'sensors'/row['rgb']).convert('RGB');im.thumbnail((w,h)); x=i*(w+12);y=49+j*(h+90)
        board.paste(im,(x+(w-im.width)//2,y+(h-im.height)//2));draw.text((x+8,y+h+9),f'{label}  ·  {t:.2f} s',font=small,fill='#152535')
        receipt[trial.name][c]=dict(file=row['rgb'],rgb_sha256=row['rgb_sha256'])
board.crop((0,0,board.width,board.height-28)).save(study/'matched-sensor-images.png',optimize=True)
(study/'matched-sensor-images.json').write_text(json.dumps(receipt,indent=2)+'\n')
