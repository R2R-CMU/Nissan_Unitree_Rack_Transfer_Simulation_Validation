"""Acceptance test: per-cell feasible fractions over N_PERT perturbations for the groups in the brief.

Usage: python -I -B feasibility_accept.py  -> prints a table and writes out/feasibility_accept.json.
Groups: shipped hand-made (ha) at its family's measured cells; p13-scr at 5, 8, 14; b3-scr at 7; bd1 at 4, 7, 13.
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np
import feasibility as F
import feasibility_run as R

model = F.Model()
der = F.derived_offsets(model)
ent = R.screen_entries()
groups = {
    'ha (shipped hand-made, block)': [(None, 'shipped_block', n) for n in (4, 5, 7, 8, 13, 14)],
    'p13-scr (pinch, pillar)': [(ent['p13-scr']['entry'], 'generated', n) for n in (5, 8, 14)],
    'b3-scr (back door)': [(ent['b3-scr']['entry'], 'generated', 7)],
    'bd1-hc (back door)': [(ent['bd1-hc']['entry'], 'generated', n) for n in (4, 7, 13)],
}
out = {}
for g, items in groups.items():
    out[g] = []
    for entry, kind, n in items:
        r = F.evaluate_cell(model, entry, kind, n, der)
        out[g].append(r)
        print(f"{g:32s} cell {n:2d}  walk_frac {r['walk_frac']:.3f}  full_frac {r['full_frac']:.3f}  {r['verdict']:10s} "
              f"walk_lim {r['walk_limiting'][:1]}  late {r['late_flags'][:1]}", flush=True)
os.makedirs(F.OUT, exist_ok=True)
json.dump(out, open(os.path.join(F.OUT, 'feasibility_accept.json'), 'w'), indent=1, default=float)
