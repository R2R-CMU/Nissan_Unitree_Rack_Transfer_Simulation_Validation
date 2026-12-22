"""Planted collisions THROUGH Checker.check, per class, on the joined route with the frozen part (case A).
 - part|hand in the retreat section: hand (arm joint offsets) moved back into the frozen part at retreat row 150.
 - part|rack, body|part: as before (part moved).
 - rack-arm classes (hand/wrist/wristyaw/elbow/rsh vs rack) and body-arm classes (hand/wrist/elbow/rsh/wristyaw vs body):
   arm joint offsets up to 1.0 rad, at the last entry row and row 0. Classes not hit are listed as NOT FLAGGED.
exit 1 if a required class is missing.
usage: planted_test3.py JOINED.npz ROUTE_V3.npz"""
import os, sys, json
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from plan_tree import *
from join_common import frozen_poses, setup_row
z = np.load(ARGV[1]); v3 = np.load(ARGV[2]); P = z['path']; F = z['finger']; sec = z['section']; kn = z['knot']; base = np.array(z['base'], float)
GAP = float(v3['gap_to_shelf_mm'][-1]) * 1e-3
chk = Checker(base, -0.20)
LAST = int(np.where(sec == 'entry')[0][-1]); POSES = frozen_poses(chk, P[LAST], GAP)
hits = {}
def rec(c, key, reason, extra):
    if c and c not in hits: hits[c] = dict(case=key, **extra, reason=str(reason)[:110])
def cls(reason):
    return reason[1] if reason and reason[0] == 'contact' else None
RET = int(np.where(sec == 'retreat')[0][len(np.where(sec == 'retreat')[0]) // 2])
# part|hand: retreat row, frozen part, arm offsets
setup_row(chk, RET, 'retreat', int(kn[RET]), F[RET], 'A', POSES)
for j in range(7):
    for dd in np.r_[np.arange(0.05, 0.61, 0.05), -np.arange(0.05, 0.61, 0.05)]:
        q = P[RET].copy(); q[j] += dd; ok, reason = chk.check(q)
        if not ok: rec(cls(reason), 'retreat_arm_j%d_%+.2f' % (j, dd), reason, dict(row=RET, joint=j, offset=float(dd)))
# part|rack and body|part: as before (part moved, not frozen)
chk.frozen_pose = None; chk.hand_part_check = False; chk.release = True
for d in np.arange(0.002, 0.012, 0.002):
    chk.part_offset = np.array([0, 0, -d]); ok, reason = chk.check(P[LAST])
    if not ok: rec(cls(reason), 'part_rack', reason, dict(d_mm=round(d * 1e3, 1))); break
chk.release = False
for dvec in ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]):
    for d in np.arange(0.01, 0.30, 0.01):
        chk.part_offset = np.array(dvec, float) * d; ok, reason = chk.check(P[0])
        if not ok and cls(reason) in ('body|part', 'part|body'):
            rec('body|part', 'part_body', reason, dict(dir=dvec, d_mm=round(d * 1e3))); break
    if 'body|part' in hits: break
chk.part_offset = None
# arm-only scans, part moved up 250 mm (out of the way), entry rows
for idx, rel in ((LAST, True), (0, False)):
    chk.release = rel; chk.part_offset = np.array([0.0, 0.0, 0.25]); chk.frozen_pose = None; chk.hand_part_check = False
    for j in range(7):
        for dd in np.r_[np.arange(0.1, 1.01, 0.1), -np.arange(0.1, 1.01, 0.1)]:
            q = P[idx].copy(); q[j] += dd; ok, reason = chk.check(q)
            if not ok: rec(cls(reason), 'arm_row%d_j%d_%+.1f' % (idx, j, dd), reason, dict(row=idx, joint=j, offset=float(dd)))
chk.part_offset = None; chk.release = False
REQ = ['part|hand', 'part|rack', 'body|part', 'rack|hand', 'rack|wrist', 'rack|wristyaw', 'rack|elbow', 'rack|rsh',
       'body|rsh', 'body|elbow', 'body|wrist', 'body|hand', 'body|wristyaw']
def norm(c):
    a, b = c.split('|'); return '|'.join(sorted([a, b]))
got = {norm(c): v for c, v in hits.items()}
missing = [r for r in REQ if norm(r) not in got]
out = dict(hits=hits, not_flagged=missing, all_flagged=(not missing))
print(json.dumps(out, indent=1, default=str), flush=True)
sys.exit(0 if not missing else 1)
