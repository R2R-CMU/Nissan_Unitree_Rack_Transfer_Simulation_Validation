"""Score saved arm postures for a follow-up inspection using only decoded head pixels."""
import sys,json
from pathlib import Path
import cv2,numpy as np
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from sim_kitting.fullstack.onboard_trials import HERE
f=HERE/'results/onboard'/sys.argv[1];s=json.loads((f/'onboard-score.json').read_text());ev=s['provenance']['vision']['events']
first=next(z['t'] for z in ev if z.get('phase')=='orient_payload');stop=next(z['t'] for z in ev if z.get('event')=='stock_pillar_reinspect_outside')
photos=f/'sensors';reader=PrintedPartReader().detector;rows=[]
for z in json.loads((photos/'exposures.json').read_text()):
    t=z['t']
    if z['camera']!='head' or not first-2.<t<stop:continue
    img=camera_frame(photos,z);corner,ids,_=reader.detectMarkers(img.rgb)
    if ids is None:continue
    h,w=img.rgb.shape[:2];valid=[]
    for i,raw in zip(ids.flat,corner):
        if 405<=i<=409:
            corner=raw.reshape(4,2);x,y=corner.mean(axis=0)
            margin=float(min(corner[:,0].min(),w-1-corner[:,0].max(),corner[:,1].min(),h-1-corner[:,1].max()))
            valid.append({'id':int(i),'x':round(float(x),1),'y':round(float(y),1),'clear_border_px':round(margin,1),
                 'head_bearing_deg':round(float(np.degrees(np.arctan2(x-img.intrinsics()[0,2],img.intrinsics()[0,0]))),1)})
    if valid:rows.append({'t':t,'best_serial':max(valid,key=lambda r:r['clear_border_px'])})
if not rows:raise SystemExit('No readable posture')
best=max(rows,key=lambda r:r['best_serial']['clear_border_px'])
out={'source':f.name,'window':[first-2,stop],'n_positive_exposures':len(rows),'last_decoded':rows[-1],'highest_clear_border':best}
print(out);Path(__file__).with_name(f.name+'-visible-pose.json').write_text(json.dumps(out,indent=2))
