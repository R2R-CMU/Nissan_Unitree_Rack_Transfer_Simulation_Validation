"""Independently decode the requested serial in wrist images, whether accepted or ignored by the controller."""
import json
from collections import Counter
from pathlib import Path
import cv2
import numpy as np
from sim_kitting.fullstack.onboard_labels import PrintedPartReader

out=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
spec=json.loads((out/'protocol.json').read_text())
cv2.setNumThreads(1)
results={}
for source,seed in spec['orders']:
    name=f"{spec['cohort']}-{seed}-head-wrist-rgbd-s{source:02d}"
    trial=root/name
    order=json.loads((trial/'work-order.json').read_text())['orders'][0]
    first=400+5*(int(order['serial'][-2:])-1)
    serial={first+i for i in (0,1,4)}
    with np.load(trial/'robot-bus.npz',allow_pickle=False) as bus:
        phase={t:str(p) for t,p in zip(bus['wrist'],bus['phase']) if t>=0}
    detector=PrintedPartReader().detector
    hits,frames,ids=Counter(),Counter(),Counter()
    for row in json.loads((trial/'sensors/exposures.json').read_text()):
        if row['camera']!='wrist':continue
        rgb=cv2.imread(str(trial/'sensors'/row['rgb']))
        _,found,_=detector.detectMarkers(rgb)
        decoded=set(map(int,found.flat)) if found is not None else set()
        t=row['t'];frames[phase[t]]+=1
        if decoded & serial:
            hits[phase[t]]+=1;ids.update(decoded & serial)
    results[name]=dict(requested_ids=sorted(serial),decoded_frame_count=sum(hits.values()),camera_frames=sum(frames.values()),decoded_by_phase=dict(hits),all_wrist_frames_by_phase=dict(frames),identified_labels=dict(ids))
(out/'wrist-serial-sightings.json').write_text(json.dumps(results,indent=2)+'\n')
