"""Compare destination rows within each fixed, matched 15-cell sweep."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np


def read_sweep(root, cohort, profiles):
    rows = []
    for source in range(1, 16):
        seed = int.from_bytes(sha256(f'reel-to-real/onboard/240613/S{source:02d}'.encode()).digest()[:4], 'big')
        starting_scene = None
        for profile in profiles:
            folder = root / f'{cohort}-{seed}-{profile}-s{source:02d}'
            score = json.loads((folder / 'onboard-score.json').read_text())
            order, = score['by_order']
            assert score['provenance']['audit_passed'] and score['kind'] == 'lane'
            assert (score['seed'], score['profile'], order['source']) == (seed, profile, source)
            if starting_scene is not None:
                assert starting_scene == score['initial_pose']
            starting_scene = score['initial_pose']
            with np.load(folder / 'trajectory.npz', allow_pickle=False) as trajectory:
                times, phases = trajectory['time'], trajectory['phase']
            first = {phase:round(float(times[np.flatnonzero(phases == phase)[0]]), 3)
                     for phase in ('preinsert','insert','lower','open','withdraw') if np.any(phases == phase)}
            rows.append(dict(run=folder.name, profile=profile, source=source,
                             destination=order['destination'], family=order['family'],
                             stop=order['stop'], unaided=bool(order['accepted'] and not order['operator_intervention']),
                             scored_drop=order['drop'], phases_entered_s=first))
    return rows


def summarize(rows):
    groups = []
    for index, label in enumerate(('top','middle','bottom')):
        group = [r for r in rows if (r['destination']-1)//5 == index]
        groups.append(dict(row=label, orders=len(group),
                           entered_insertion=sum('insert' in r['phases_entered_s'] for r in group),
                           commanded_release=sum('open' in r['phases_entered_s'] for r in group),
                           completed_without_help=sum(r['unaided'] for r in group),
                           drops_at_any_phase=sum(r['scored_drop'] for r in group),
                           terminal_reasons=dict(Counter(r['stop'] for r in group))))
    return groups


if __name__ == '__main__':
    root, output = map(Path,sys.argv[1:])
    result = {'method':'Single-cell tests on the same 15 predeclared starts (240613 seed block). Row is the requested destination. Entered insertion/open are commanded phases, not evidence of physical support or contact. All tests retain drops and interventions.'}
    for cohort in ('inspection-d','receiver-l','insertion-e'):
        profiles = ['head-rgb','head-rgbd']
        rows = read_sweep(root,cohort,profiles)
        result[cohort] = {'profiles':profiles,'summary':summarize(rows),'orders':rows}
    output.write_text(json.dumps(result,indent=2)+'\n')
