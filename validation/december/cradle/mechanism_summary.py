"""Summarise evaluator-side pad contact logs (engine --mechanism). Development diagnostic only.

Usage: python -I mechanism_summary.py RUN_DIR [RUN_DIR ...]
Reads mechanism.npz and audit.json from each trial folder. Does not touch the simulator.
"""
import json, sys
from pathlib import Path
import numpy as np

HOLD = 'hold for visual check'
PRE = ('close', 'check grip', 'lift', 'withdraw', 'turn trim downward')
DT = 0.001
SLIP_EPS = 1e-4  # m/s, below this a sample is treated as not slipping


def bins(ratio):
    return {'r<0.9': ratio < 0.9, '0.9<=r<0.95': (ratio >= 0.9) & (ratio < 0.95), 'r>=0.95': ratio >= 0.95}


def summarise(folder):
    z = np.load(folder / 'mechanism.npz')
    audit = json.loads((folder / 'audit.json').read_text())
    phase = z['phase']; slip = z['slip_t_mps']; ratio = z['cone_ratio']; geom = z['geom']
    out = {'id': folder.name, 'solver': json.loads((folder / 'config.json').read_text()).get('solver', 'release'),
           'grip_drift_mm': audit.get('grip_drift_mm'), 'grip_angle_deg': audit.get('grip_angle_deg'),
           'closure_end_mm': audit.get('closure_end_mm'), 'closure_end_deg': audit.get('closure_end_deg'),
           'retention_screen': audit.get('retention_screen'), 'closure_screen': audit.get('closure_screen')}
    finite = np.isfinite(ratio)
    out['nan_ratio_rows'] = int((~finite).sum())
    for label, mask in [('hold', np.isin(phase, [HOLD])), ('closure_to_hold', np.isin(phase, PRE))]:
        m = mask & finite
        path = slip * DT * 1000.  # mm of contact slip per tick
        total = float(path[m].sum())
        shares = {k: (float(path[m & v].sum()) / total if total > 0 else float('nan')) for k, v in bins(ratio).items()}
        slipping = m & (slip > SLIP_EPS)
        out[label] = dict(slip_path_mm=round(total, 3), share=shares,
                          median_ratio_when_slipping=(round(float(np.median(ratio[slipping])), 3) if slipping.any() else None),
                          peak_ratio=round(float(ratio[m].max()), 3) if m.any() else None,
                          peak_slip_mm_s=round(float(slip[m].max() * 1000), 3) if m.any() else None)
    # Group by robot-side body (pad geoms are named, other robot geoms are not).
    body = z['body']
    out['per_body_hold'] = {}
    hold = np.isin(phase, [HOLD]) & finite
    for b in sorted(set(body.tolist())):
        sel = hold & (body == b)
        if not sel.any():
            continue
        out['per_body_hold'][b] = dict(slip_path_mm=round(float((slip[sel] * DT * 1000.).sum()), 3),
                                       mean_cone_ratio=round(float(ratio[sel].mean()), 3),
                                       mean_normal_n=round(float(z['normal_n'][sel].mean()), 3))
    return out


if __name__ == '__main__':
    rows = [summarise(Path(p)) for p in sys.argv[1:]]
    print(json.dumps(rows, indent=1))
