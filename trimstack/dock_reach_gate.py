"""Dock acceptance gate: is the measured base estimate plannable by the insert planner?

Lookup only. It reads the carry-start reach table (trimstack/reach_carry_table.json, built from the
carry-start reach map) and answers whether the nearest measured grid cell at the estimated tilt was
plannable. It never calls the planner (one planner call is about 12.5 s mean on that map).

Gated by TRIM_DOCK_REACH_GATE (default off). Simulation only; policy inputs are sensors only, so the
caller must pass the tag-fit range, lateral and gate yaw, and the IMU pitch and roll.
"""
import json
import os
from functools import lru_cache

import numpy as np

REACH_GATE_ON = os.environ.get('TRIM_DOCK_REACH_GATE', '0') == '1'   # experiment (default off)
TABLE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'reach_carry_table.json')
TILT_MATCH_DEG = 2.5     # a tilt farther than this from every measured tilt is "unknown" (not plannable by assumption)


@lru_cache(maxsize=1)
def _table():
    with open(TABLE_PATH) as f:
        d = json.load(f)
    g = d['grid']
    steps = {k: (g[k][0], g[k][1], g[k][2]) for k in ('range_m', 'lateral_m', 'yaw_deg')}
    tilts = []
    for v in d['tilts'].values():
        cells = np.array(v['plannable_cells'], float).reshape(-1, 3)
        tilts.append((float(v['pitch_deg']), float(v['roll_deg']), {tuple(np.round(c, 6)) for c in cells}))
    return steps, tilts


def _nearest(val, lo, hi, step):
    """Nearest grid value and whether val lies inside the grid (with half-step tolerance)."""
    n = int(round((hi - lo) / step)) + 1
    idx = int(round((val - lo) / step))
    inside = (lo - step / 2) <= val <= (hi + step / 2)
    idx = min(max(idx, 0), n - 1)
    return lo + idx * step, inside


def plannable(range_m, lateral_m, yaw_rad, pitch_deg, roll_deg):
    """Return (verdict, reason). verdict is True (plannable), False (not plannable) or None (tilt unknown).

    Callers apply REACH_GATE_ON themselves; this function does not read the flag.
    Cell lookup is nearest-grid (the same rounding used for the 71-end re-score). Out-of-grid is not plannable.
    """
    if not all(np.isfinite(x) for x in (range_m, lateral_m, yaw_rad, pitch_deg, roll_deg)):
        return None, 'non-finite input'
    steps, tilts = _table()
    best = min(tilts, key=lambda t: (t[0] - pitch_deg) ** 2 + (t[1] - roll_deg) ** 2)
    if np.hypot(best[0] - pitch_deg, best[1] - roll_deg) > TILT_MATCH_DEG:
        return None, 'tilt outside measured set'
    (r0, r1, rs), (l0, l1, ls), (y0, y1, ys) = steps['range_m'], steps['lateral_m'], steps['yaw_deg']
    r, r_in = _nearest(range_m, r0, r1, rs)
    la, l_in = _nearest(lateral_m, l0, l1, ls)
    yd, y_in = _nearest(np.degrees(yaw_rad), y0, y1, ys)
    if not (r_in and l_in and y_in):
        return False, 'outside reach grid'
    key = (round(float(r), 6), round(float(la), 6), round(float(yd), 6))
    return (key in best[2]), ('cell %s' % (key,))
