"""Arm IK and rack-collision check for a near-COM pinch on part1 at S13 (no hand grasp, no trial).
Takes library part1 candidates, shifts each hand pose along part x so that its contact centroid lands on
the target part x (-0.06 or -0.05), keeps the library hand orientation, and asks the trimstack right-arm
solver for that hand pose from the S13 dock posture. Reports IK success, the arm/hand collision check
(_Arm.ff raises on rack or self collision), and the wrist world x against the rack front (x = 0) minus 10 mm.
Usage: TRIM_ROOT=/home/r2r/nissan_workcell_2026-12-13 TRIM_RUNS=<private dir> python -B ik_window.py
"""
import sys, os, json
import numpy as np
sys.path.insert(0, '/home/r2r/nissan-dec-wt-regrasp-com/trimstack')
from pathlib import Path
import motion as M

ROOT = Path(os.environ['TRIM_ROOT'])
runs = os.environ['TRIM_RUNS']
L = json.load(open(runs + '/libraries/part1.json'))
recs, slots, parts = M._layout(ROOT)
arm = M._Arm(ROOT)
pl = [p for p in json.load(open(ROOT / 'scene.json'))['placements'] if p['slot'] == 'S13'][0]
w, x, y, z = pl['quat']
Rp = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
T_wp = np.eye(4); T_wp[:3, :3] = Rp; T_wp[:3, 3] = pl['pos']
start = M.dock_qpos(ROOT, 'S13')
for target in [-0.06, -0.05]:
    for c in L['candidates']:
        if c['id'] not in ('part1-83-66784-c42', 'part1-83-66784-c80', 'part1-83-35696-c80', 'part1-37-8290-c80'):
            continue
        Tph = np.array(c['T_part_hand'], float)
        cx = np.mean([k['point_part_m'][0] for k in c['contacts']])
        Tp = Tph.copy(); Tp[0, 3] += target - cx   # translate hand along part x only
        h = T_wp @ Tp
        out = dict(target=target, id=c['id'], wrist_world_x=round(float(h[0, 3]), 4),
                   clearance_to_front_mm=round(-(float(h[0, 3]) + 0.010) * 1000, 1))
        try:
            q = arm.solve(start.copy(), h[:3, 3], h[:3, :3])
            arm.ff(q)
            out['ik'] = 'ok'
            out['rack_self_collision_free'] = True
        except M.Unreachable as e:
            out['ik'] = 'fail: ' + str(e)
        print(json.dumps(out), flush=True)
