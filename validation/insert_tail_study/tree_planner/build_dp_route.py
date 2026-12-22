"""Build a joined route from the search rows + root row of a joined route and the DP chain (arm from chain_dp, waist from the
reference ramps). usage: build_dp_route.py JOINED.npz CHAIN_DP.npz OUT.npz"""
import os, sys, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import wy_ramp, roll_ramp
z = np.load(ARGV[1]); c = np.load(ARGV[2])
P = z['path']; base = z['base']
nroot = 12                                             # joined_k18s1_e4: 13 search rows, root = row 12 (knot 18)
head = P[:nroot + 1]                                     # search rows + root row (knot start_knot)
rows = [np.r_[a, wy_ramp(int(k)), roll_ramp(int(k))] for k, a in zip(c['knot'], c['arm'])]
path = np.vstack([head, np.array(rows)])
kn = np.r_[np.full(nroot + 1, -1), c['knot']]
sec = np.array(['search'] * nroot + ['entry'] * (len(path) - nroot), dtype='<U8')
# the root row keeps its own values (equal to the joined route root)
np.savez(ARGV[3], path=path, knot=kn, section=sec, base=base, REL=int(c['REL']), finger=z['finger'][:len(path)] if 'finger' in z.files else np.zeros((0, 7)))
steps = np.max(np.abs(np.diff(path[:, :9], axis=0)), axis=1)
print('rows', len(path), 'max joint step %.4f rad' % steps.max(), flush=True)
