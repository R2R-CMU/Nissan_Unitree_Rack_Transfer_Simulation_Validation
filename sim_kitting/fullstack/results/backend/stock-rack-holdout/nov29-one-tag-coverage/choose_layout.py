"""Choose prints from the two training trajectories and record their actual exposure patterns."""
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path
import cv2
from sim_kitting.fullstack.navigation import TAG_FAMILY
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
study=Path(__file__).resolve().parent
cfg=json.loads((study/'protocol.json').read_text())
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
ids=sorted(surveyed_tag_corners());assert len(ids)==13
det=cv2.aruco.ArucoDetector(TAG_FAMILY,cv2.aruco.DetectorParameters())
frames=[];by_run={}
for seed in cfg['training_seeds']:
    folder=runs/f"{cfg['training_source']}-{seed}-head-rgb-s08"; so=folder/'sensors'
    manifest=json.loads((so/'exposures.json').read_text()); patterns=[]
    for ex in manifest:
        assert ex['camera']=='head' and 'depth' not in ex
        img=cv2.imread(str(so/ex['rgb']));rgb=cv2.cvtColor(img,cv2.COLOR_BGR2RGB)
        assert sha256(rgb.tobytes()).hexdigest()==ex['rgb_sha256']
        _,decoded,_=det.detectMarkers(cv2.cvtColor(img,cv2.COLOR_BGR2GRAY))
        keep=sorted(set(ids)&set(map(int,decoded.flatten() if decoded is not None else [])))
        frames.append(keep);patterns.append(keep)
    by_run[folder.name]=dict(frames=len(patterns),rows=patterns,sha256=sha256(json.dumps(patterns).encode()).hexdigest())
weights=Counter(tuple(row) for row in frames if row)
best=None
for count in range(1,len(ids)+1):
    valid=[]
    for keep in combinations(ids,count):
        subset=set(keep)
        seen=[(len(subset.intersection(pat)),n) for pat,n in weights.items()]
        if all(k>0 for k,n in seen):valid.append((-sum(min(2,k)*n for k,n in seen),keep))
    if valid:
        rank,keep=min(valid);best=list(keep);ties=len(valid);break
assert best and len(best)<len(ids)
results=dict(installed_ids=ids,kept_ids=best,removed_ids=sorted(set(ids)-set(best)),tied_min_cardinality=ties,
             training_frame_count=len(frames),raw_without_13=sum(not g for g in frames),single_or_more=sum(bool(g) for g in frames),
             control_two_or_more=sum(len(g)>=2 for g in frames),reduced_two_or_more=sum(len(set(g)&set(best))>=2 for g in frames),inputs=by_run)
for name,report in [('reduced',results),('zero',dict(installed_ids=ids,kept_ids=[],removed_ids=ids))]:
    path=study/(name+'-layout.json');text=json.dumps(report,indent=2)+'\n'
    if path.exists():assert path.read_text()==text
    else:path.write_text(text)
print('Retained marker IDs',best,'from',len(ids),flush=True)
