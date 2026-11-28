"""Check a directional insertion watchdog from real G1 head frames only."""
from pathlib import Path
import sys,json,xml.etree.ElementTree as ET
import numpy as np,cv2
from sim_kitting.fullstack.onboard_top_empty import optical_fit
from sim_kitting.fullstack.onboard_labels import PrintedPartReader
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.compact_cell import local
cv2.setNumThreads(1)
prefix=Path('sim_kitting/fullstack/results/onboard')
def run(slug):
 dr=prefix/slug;s=json.loads((dr/'onboard-score.json').read_text())
 ev=s['provenance']['vision']['events'];start=next(e['t'] for e in ev if e.get('phase')=='insert')
 end=next((e['t'] for e in ev if e['t']>start and 'phase' in e),s['sim_seconds'])
 photos=dr/'sensors';surveyed={i:v for i,v in surveyed_tag_corners().items() if 190<=i<=209 or 330<=i<=344}
 calibration_path=dr/'robot-calibration.xml'
 if not calibration_path.is_file():calibration_path=dr/'scene.xml'
 # Archival D captures predate per-frame intrinsics. Only the fixed head lens scalar is read.
 head=ET.parse(calibration_path).find(".//camera[@name='g1_head_rgb']")
 detector=PrintedPartReader().detector;observations=[];peak=-np.inf;streak=[];decision=None
 for event in json.loads((photos/'exposures.json').read_text()):
  t=event['t']
  if event['camera']!='head' or not start-.015<t<end:continue
  event=dict(name="g1_head_rgb",fovy=float(head.get("fovy")),**{k:v for k,v in event.items() if k not in ("name","fovy")}) if "fovy" not in event else event
  frame=camera_frame(photos,event);cs,ids,_=detector.detectMarkers(frame.rgb);det={} if ids is None else {int(k):quad.reshape(4,2) for k,quad in zip(ids.flat,cs)};fixed=sorted(surveyed.keys() & det.keys())
  row=dict(t=round(t,3),tags=fixed,serial=sorted(det.keys() & set(range(405,410))))
  observations.append(row)
  if len(fixed)<2:continue
  fit=optical_fit(det,surveyed,frame.depth,frame.intrinsics(),(.12,3.0))
  if fit is None:continue
  R,c=fit;origin=local('target',R.T@(-c));x=origin[0];peak=max(peak,x)
  row.update(camera_in_rack=origin.round(4).tolist(),retreat_from_furthest_mm=round((peak-x)*1000,2))
  if peak-x>.08:
   if streak and t-streak[-1]>.3:streak=[]
   streak.append(t)
   if len(streak)>=3 and decision is None:decision={'t':round(t,3),'rack_tags':fixed,'retreat_mm':row['retreat_from_furthest_mm'],'elapsed_since_insert':round(t-start,3),'seconds_prior_to_stop_or_transition':round(end-t,3)}
  else:streak=[]
 return dict(slug=slug,insert=start,end_insert=end,stop=s['stop'],accepted=s['by_order'][0]['accepted'],decision=decision,photons=observations)
d=run(sys.argv[1]);Path('/tmp/r2r-d02-watch-'+sys.argv[1]+'.json').write_text(json.dumps(d));print(d['slug'],len(d['photons']),d['decision'])
