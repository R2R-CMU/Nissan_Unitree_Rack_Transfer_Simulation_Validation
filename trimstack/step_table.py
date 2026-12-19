"""dev/nav3 step-response table: realized vs commanded body twist from standstill (unloaded, simulation only).

Runs trimstack.loco_study conditions cmd:vx,vy,wz (3 s command after a random onset in 0.5-0.75 s) and prints
commanded vs realized body velocity means over the command window. Realized values come from plant truth and are
used for scoring only; the controller sees only the usual sensor stream. Records are written under --base.

Run: TRIM_ROOT=... TRIM_MODELS=... python -m trimstack.step_table --base DIR --seeds 1 2
"""
import argparse
import json
from pathlib import Path

from . import loco_study

YAW = [.10, .20, .30, .40]
LAT = [.05, .10, .15]
FWD = [.10, .20]


def conditions():
    out = [('yaw', w, f'cmd:0,0,{w}') for w in YAW]
    out += [('lat', v, f'cmd:0,{v},0') for v in LAT]
    out += [('fwd', v, f'cmd:{v},0,0') for v in FWD]
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', type=Path, required=True)
    ap.add_argument('--seeds', type=int, nargs='+', default=[1])
    a = ap.parse_args()
    rows = []
    for seed in a.seeds:
        for kind, cmd, cond in conditions():
            d = a.base / f'{cond.replace(":", "_").replace(",", "_")}-s{seed}'
            rep = loco_study.run(d, cond, seed, 0., solver='stick')
            if kind == 'yaw':
                real, want = rep['achieved_wz_mean'], cmd
            elif kind == 'lat':
                real, want = rep['achieved_body_vy_mean'], cmd
            else:
                real, want = rep['achieved_body_vx_mean'], cmd
            rows.append(dict(kind=kind, cmd=cmd, seed=seed, realized=real, fell=rep['fell']))
    (a.base / 'step_table.json').write_text(json.dumps(rows, indent=1) + '\n')
    for r in rows:
        print(f"{r['kind']:4s} cmd {r['cmd']:+.2f} seed {r['seed']} realized {r['realized']:+.3f} fell {r['fell']}")
