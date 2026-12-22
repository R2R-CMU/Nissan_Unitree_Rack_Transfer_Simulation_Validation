"""Joined route, 9 columns per row: 7 right-arm joints, waist yaw, waist roll, pitch fixed -0.08 (not stored).
Rows: search section front -> inside root (planner state, roll free), then chain section knot+1 .. REL from the goal set
gs_x40_dz20.npz (path_arm of the node that equals the inside root). Chain waist = reference ramp (yaw, roll) of each knot.
usage: join2.py PATH.npz GS.npz OUT.npz"""
import os, sys, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
P = np.load(ARGV[1])['path']; gs = np.load(ARGV[2]); OUT = ARGV[3]
REL = int(gs['REL'])
root = P[0]
cand = [n for n in range(len(gs['knot'])) if np.max(np.abs(gs['arm'][n] - root[:7])) < 1e-3]
assert cand, 'inside root is not a goal-set node'
n = cand[0]; k0 = int(gs['knot'][n])
rows = [P[::-1][i] for i in range(len(P))]; sec = ['search'] * len(rows); knot = [-1] * len(rows); dz = [0.0] * len(rows)
for j in range(k0 + 1, REL + 1):
    a = gs['path_arm'][n][j]
    assert np.all(np.isfinite(a)), 'chain gap at knot %d' % j
    rows.append(np.r_[a, wy_ramp(j), roll_ramp(j)]); sec.append('chain'); knot.append(j)
    dz.append(0.020 if 16 <= j <= 48 else (0.020 * (64 - j) / 16 if 48 < j < 64 else 0.0))
R = np.array(rows, float)
np.savez(OUT, path=R, section=np.array(sec), knot=np.array(knot), dz=np.array(dz), base=np.array(pelvis_for(-0.40, 0.0, 20.0)),
         inside_knot=k0, REL=REL, columns='arm7,waist_yaw,waist_roll; pitch -0.08')
print(dict(points=len(R), search=sec.count('search'), chain=sec.count('chain'), inside_knot=k0, REL=REL), flush=True)
