"""Decode camera images for the declared design group, freeze the solution, then inspect holdouts."""
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import cv2
from sim_kitting.fullstack.navigation import TAG_FAMILY

study=Path(__file__).resolve().parent
read=lambda p:json.loads(p.read_text())
plan=read(study/'protocol.json')
orders=read(study.parent/'protocol.json')['cases']
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
ids=set(plan['available_rack_ids'])
detector=cv2.aruco.ArucoDetector(TAG_FAMILY,cv2.aruco.DetectorParameters())
assert len(ids)==44


def decode(case):
    folder=runs/f"{plan['design_recording_cohort']}-{case['seed']}-head-rgb-s{case['source']:02d}"/'sensors'
    rows=[]
    for ex in read(folder/'exposures.json'):
        assert ex['camera']=='head' and not ex.get('depth')
        bgr=cv2.imread(str(folder/ex['rgb']))
        rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        assert sha256(rgb.tobytes()).hexdigest()==ex['rgb_sha256']
        _,found,_=detector.detectMarkers(cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY))
        seen=set(map(int,found.ravel())) if found is not None else set()
        rows.append([ex['t'],sorted(seen&ids)])
    return rows


if __name__=='__main__':
    design={str(c['source']):decode(c) for c in orders if c['source'] in plan['design_sources']}
    solver=subprocess.run(['/usr/bin/python3',str(study/'solve.py')],input=json.dumps({'ids':sorted(ids),'rows':design}),text=True,capture_output=True,check=True)
    solution=json.loads(solver.stdout)
    selected=study/'selected.json'
    if selected.exists():assert read(selected)==solution
    else:selected.write_text(json.dumps(solution,indent=2)+'\n')
    (study/'design-frames.json').write_text(json.dumps(design,separators=(',',':'))+'\n')
    held={str(c['source']):decode(c) for c in plan['cases']}
    (study/'heldout-frames.json').write_text(json.dumps(held,separators=(',',':'))+'\n')
    print('Frozen signs',solution['kept_ids'],'design and held-out source cells',list(design),list(held))
