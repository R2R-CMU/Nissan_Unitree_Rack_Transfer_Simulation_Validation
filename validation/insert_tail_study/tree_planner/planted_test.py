"""Planted collisions THROUGH Checker.check, one per pair class. A clean base state must pass; for each class, a planted
shift (part offset in world, or an arm joint offset) must make check() fail with a reason of that class.
usage: planted_test.py JOINED.npz"""
import os, sys, json, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
z = np.load(ARGV[1]); P = z['path']; base = np.array(z['base'], float)
chk = Checker(base, -0.20)
def cls(reason):
    if not reason or reason[0] != 'contact': return None
    return tuple(sorted(reason[1].split('|')))
res = {}
# clean states must pass
for name, idx in (('front_row0', 0), ('entry_row30', 30), ('release_last', len(P) - 1)):
    chk.release = (name == 'release_last'); chk.part_offset = None
    ok, reason = chk.check(P[idx]); res['clean_' + name] = dict(ok=bool(ok), reason=str(reason))
# part-rack: part moved down into the shelf at the release state
chk.release = True
hit = None
for d in np.arange(0.002, 0.030, 0.002):
    chk.part_offset = np.array([0, 0, -d]); ok, reason = chk.check(P[-1])
    if not ok and cls(reason) == ('part', 'rack'): hit = (round(d * 1e3, 1), str(reason)[:120]); break
res['planted_part_rack'] = hit
# part-body: part moved sideways/up toward the torso at the front state (scan 6 directions)
chk.release = False; hit = None
for dvec in ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]):
    for d in np.arange(0.005, 0.060, 0.005):
        chk.part_offset = np.array(dvec, float) * d; ok, reason = chk.check(P[0])
        if not ok and cls(reason) in (('body', 'part'), ('part', 'rsh'), ('elbow', 'part'), ('part', 'wrist'), ('part', 'wristyaw')):
            hit = (dvec, round(d * 1e3, 1), str(reason)[:120]); break
    if hit: break
res['planted_part_body'] = hit
chk.part_offset = None
# arm joint offsets for hand-rack and arm-body
def arm_scan(base_idx, want):
    for j in range(7):
        for dd in (0.1, 0.2, 0.3, 0.4, 0.5, -0.1, -0.2, -0.3, -0.4, -0.5):
            q = P[base_idx].copy(); q[j] += dd
            chk.release = (base_idx == len(P) - 1)
            ok, reason = chk.check(q)
            c = cls(reason)
            if not ok and c is not None and want(c):
                return dict(joint=j, offset=dd, reason=str(reason)[:120])
    return None
res['planted_hand_rack'] = arm_scan(len(P) - 1, lambda c: 'rack' in c and any(x in c for x in ('hand', 'wrist', 'wristyaw')))
res['planted_arm_body'] = arm_scan(0, lambda c: 'body' in c and any(x in c for x in ('hand', 'wrist', 'elbow', 'rsh', 'wristyaw')))
passed = all([res['clean_front_row0']['ok'], res['clean_entry_row30']['ok'], res['clean_release_last']['ok'],
              res['planted_part_rack'] is not None, res['planted_part_body'] is not None,
              res['planted_hand_rack'] is not None, res['planted_arm_body'] is not None])
res['all_classes_flagged'] = bool(passed)
print(json.dumps(res, indent=1, default=str), flush=True)
