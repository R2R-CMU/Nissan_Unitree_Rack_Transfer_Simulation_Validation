"""Tabulate Amendment 5b trials: drift, screens, cycle time, and per-phase cone shares.

Usage: python -I motion_table.py RUN_DIR [RUN_DIR ...]. Reads audit.json, config.json, mechanism.npz.
Full cone ratio uses torsion (friction[2], f[3]) per the corrected Amendment 5 logging.
"""
import json, sys
from pathlib import Path
import numpy as np

DT = 0.001
PHASES = {'lift': ('lift',), 'withdraw': ('withdraw',), 'turn': ('turn trim downward',), 'hold': ('hold for visual check',)}


def row(folder):
    f = Path(folder)
    a = json.loads((f / 'audit.json').read_text())
    c = json.loads((f / 'config.json').read_text())
    z = np.load(f / 'mechanism.npz')
    ph = z['phase']; fin = np.isfinite(z['cone_ratio_full'])
    slip = z['slip_t_mps'] * DT; fr = z['cone_ratio_full']
    out = {'id': f.name, 'solver': c.get('solver', 'release'), 'motion': c.get('motion', 'baseline'),
           'slot': c['slot'] if 'slot' in c else None,
           'hold_drift_mm': a.get('grip_drift_mm'), 'hold_deg': a.get('grip_angle_deg'),
           'closure_end_mm': a.get('closure_end_mm'), 'closure_end_deg': a.get('closure_end_deg'),
           'retention_screen': a.get('retention_screen'), 'closure_screen': a.get('closure_screen'),
           'sim_seconds': a.get('sim_seconds'), 'left_contacts': a.get('left_contact_steps'), 'stop': a.get('stop')}
    for name, phs in PHASES.items():
        m = np.isin(ph, phs) & fin
        tot = slip[m].sum()
        out[f'{name}_slip_mm'] = round(float(tot * 1000), 2)
        out[f'{name}_r_lt09'] = round(float(slip[m & (fr < .9)].sum() / tot), 3) if tot > 0 else None
        out[f'{name}_r_ge095'] = round(float(slip[m & (fr >= .95)].sum() / tot), 3) if tot > 0 else None
    return out


if __name__ == '__main__':
    seen, rows = set(), []
    for path in sys.argv[1:]:
        name = Path(path).name
        if name in seen:
            continue  # each trial folder is counted once
        seen.add(name)
        rows.append(row(path))
    print(json.dumps(rows, indent=1))
