"""TRIM_DEST_WINDOW_BAND (NOTES 39p, 39q): per-grasp dock window derived from the planner reach grids.

Derivation (reproducible, read from window_band.json; the test recomputes it):
1. lateral: a dx is usable when every grid point with |dy| <= 3 cm plans (the lateral window is |ey| <= 0.03);
2. yaw: intersect with the dy 0 plannable dx ranges at -2.5 and +2.5 deg (the yaw window is 3 deg);
3. the usable dx run is shrunk by 1 cm on each side (margin);
4. ex = range + goal[0] = -dx (rack front at x = 0, DOCK_BASE x = -0.51 => range = 0.51 - dx), so the dx run maps to an ex
   interval [-dx_hi, -dx_lo] (in cm / 100);
5. the aim goes to the centre c of that interval (goal[0] = INSERT_X - c), and the window is re-expressed in the aim
   coordinate: ex_aim = ex - c, so it is centred on 0 by construction.
The grid edge at dx = +10 is open (the planner was not measured beyond it), so it is treated as a bound.
"""
import json
import os

_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'window_band.json')
LAT_DY_CM = 3
MARGIN_CM = 1


def load():
    with open(_PATH) as f:
        return json.load(f)['grasps']


def derive(grasp, grasps=None):
    """Return dict(dx_lo, dx_hi, ex_lo, ex_hi, centre) in old ex units, or None when the grasp is unknown or the run is empty."""
    grasps = load() if grasps is None else grasps
    g = grasps.get(grasp)
    if g is None:
        return None
    grid = g['grid']
    lat = [dx for dx in range(-10, 11) if all(grid[str(dx)][k] == 'F' for k in range(5 - LAT_DY_CM, 5 + LAT_DY_CM + 1))]
    yaw_m = set(range(g['yaw25_dy0']['-2.5'][0], g['yaw25_dy0']['-2.5'][1] + 1))
    yaw_p = set(range(g['yaw25_dy0']['+2.5'][0], g['yaw25_dy0']['+2.5'][1] + 1))
    ok = sorted(set(lat) & yaw_m & yaw_p)
    if not ok:
        return None
    if ok != list(range(ok[0], ok[-1] + 1)):
        raise ValueError('window_band: usable dx set for %s is not contiguous: %r' % (grasp, ok))
    lo, hi = ok[0] + MARGIN_CM, ok[-1] - MARGIN_CM
    if lo > hi:
        return None
    ex_lo, ex_hi = -hi / 100.0, -lo / 100.0
    return dict(dx_lo=lo, dx_hi=hi, ex_lo=ex_lo, ex_hi=ex_hi, centre=(ex_lo + ex_hi) / 2.0)
