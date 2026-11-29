"""Design the marker choice from exactly the two declared D08 head-camera training recordings."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
import json
import cv2
import numpy as np
import subprocess
from sim_kitting.fullstack.navigation import TAG_FAMILY
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners

study=Path(__file__).resolve().parent;plan=json.loads((study/'protocol.json').read_text())
assert plan['training']==[4219627971,589420883]
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
fixed=set(surveyed_tag_corners());assert len(fixed)==45 and not fixed&{118,119,120,121}
det=cv2.aruco.ArucoDetector(TAG_FAMILY,cv2.aruco.DetectorParameters())
patterns=[];evidence={}
for seed in plan['training']:
    p=root/f"{plan['control']}-{seed}-head-rgb-s08"/'sensors'
    rows=json.loads((p/'exposures.json').read_text());selected=[]
    for row in rows:
        assert row['camera']=='head' and not row.get('depth')
        image=cv2.imread(str(p/row['rgb']));rgb=cv2.cvtColor(image,cv2.COLOR_BGR2RGB);assert sha256(rgb.tobytes()).hexdigest()==row['rgb_sha256']
        _,dec,_=det.detectMarkers(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY));ids=tuple(sorted(fixed & (set(map(int,dec.flatten())) if dec is not None else set())))
        selected.append(ids)
    patterns+=selected;evidence[seed]={'count':len(selected),'detections_sha256':sha256(json.dumps(selected).encode()).hexdigest(),'saw':sorted(set().union(*(set(x) for x in selected)))}
ids=sorted(fixed);unique=sorted(set(patterns)-{()})
child=subprocess.run(['/usr/bin/python3',str(study/'solve_visibility.py')],input=json.dumps({'ids':ids,'unique':unique}),text=True,check=True,capture_output=True)
solution=json.loads(child.stdout);keep=solution['keep'];assert all(len(set(keep)&set(pat))>=min(2,len(pat)) for pat in patterns)
out={'installed_ids':ids,'kept_ids':keep,'removed_ids':sorted(fixed-set(keep)),'minimum_under_training_visibility_rule':len(keep),'training_runs':evidence,'unique_nonempty_patterns':len(unique),'training_exposures':len(patterns),'empty_exposures':patterns.count(()),'solver':solution["message"],'optimality_gap':solution["gap"]}
target=study/'selected.json';encoded=json.dumps(out,indent=2)+'\n'
if target.exists():assert target.read_text()==encoded
else:target.write_text(encoded)
print('Frozen training-based subset:',keep,flush=True)
