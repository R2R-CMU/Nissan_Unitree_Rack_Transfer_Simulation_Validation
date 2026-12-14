"""Recheck Amendment 5 mechanism verdicts from mechanism.npz. Development diagnostic only.

Splits pre-hold slip by phase (lift, withdraw, turn), reports hold shares unrounded,
and reports pad-only versus all robot-part contacts. Usage: python -I mechanism_recheck.py RUN_DIR ...
"""
import sys
from pathlib import Path
import numpy as np

DT = 0.001
HOLD = 'hold for visual check'
PRE_PHASES = ('lift', 'withdraw', 'turn trim downward')
PAD_BODIES = ('right_hand_thumb_2_link', 'right_hand_index_1_link', 'right_hand_middle_1_link')


def shares(path, ratio, mask):
    tot = path[mask].sum()
    if tot <= 0:
        return None
    return {'r<0.9': float(path[mask & (ratio < .9)].sum() / tot),
            'r0.9-0.95': float(path[mask & (ratio >= .9) & (ratio < .95)].sum() / tot),
            'r>=0.95': float(path[mask & (ratio >= .95)].sum() / tot), 'total_mm': float(tot * 1000)}


def run(folder):
    z = np.load(Path(folder) / 'mechanism.npz')
    phase, body, ratio = z['phase'], z['body'], z['cone_ratio']
    slip = z['slip_t_mps'] * DT
    fin = np.isfinite(ratio)
    res = {'id': Path(folder).name}
    pads = np.isin(body, PAD_BODIES)
    for label, sel in [('pad_only', pads), ('all_contacts', np.ones_like(pads))]:
        res[label] = {'hold': shares(slip, ratio, (phase == HOLD) & fin & sel)}
        for ph in PRE_PHASES:
            res[label][ph] = shares(slip, ratio, (phase == ph) & fin & sel)
    return res


if __name__ == '__main__':
    import json
    print(json.dumps([run(p) for p in sys.argv[1:]], indent=1))
