import json
from pathlib import Path
import numpy as np
from sim_kitting.fullstack.onboard_top_empty import optical_fit
from sim_kitting.fullstack.onboard_vision import OnboardVision
from sim_kitting.fullstack.onboard_labels import _face_corners,_faces,PrintedPartReader
from sim_kitting.fullstack.onboard_replay import camera_frame
reader=PrintedPartReader(); geom={410+i:_face_corners(f) for i,f in enumerate(_faces('upper_hatch_finisher'))}
for seed in (1059548187,1939906775):
 f=Path(f'sim_kitting/fullstack/results/onboard/top-combined-ag-{seed}-head-rgbd-s03');tr=np.load(f/'trajectory.npz');out={}
 for r in json.loads((f/'sensors/exposures.json').read_text()):
  if r['camera']!='head':continue
  fr=camera_frame(f/'sensors',r);i=np.abs(tr['time']-fr.timestamp).argmin();p=str(tr['phase'][i])
  if p not in ('reach_pre','enter','reach','close','lift','extract'):continue
  corner,ids,_=reader.detector.detectMarkers(fr.rgb)
  m={} if ids is None else {int(k):q.reshape(4,2) for k,q in zip(ids.flat,corner)}
  fit=optical_fit(m,geom,fr.depth,fr.intrinsics(),(.28,3.))
  out.setdefault(p,[]).append(round(fr.timestamp,3) if fit else None)
 print(seed,{k:[len(q), len([v for v in q if v]), [v for v in q if v][-1:]] for k,q in out.items()},flush=True)
