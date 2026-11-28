"""Locate scored drops in saved physics. This reader never runs inside the policy."""
import argparse
from collections import Counter
import json
from pathlib import Path

import mujoco
import numpy as np


def first_drop(model, trace, order_index, source):
    data = mujoco.MjData(model)
    body = model.body(f'part_{source:02d}').id
    floor = model.geom('floor').id
    right = np.array([model.body(i).name.startswith('right_hand_') for i in model.geom_bodyid])
    touched = False
    peak = None
    first_free = None
    for i in np.flatnonzero(trace['order_index'] == order_index):
        data.qpos[:] = trace['qpos'][i]
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_collision(model, data)
        contacts = data.contact
        pairs = contacts.geom[:data.ncon]
        sides = model.geom_bodyid[pairs] == body
        selected = sides.any(axis=1) & (contacts.dist[:data.ncon] <= .0005)
        others = np.where(sides[selected, 0], pairs[selected, 1], pairs[selected, 0])
        touched = touched or bool(right[others].any())
        z = float(data.xpos[body, 2])
        hit_floor = bool((others == floor).any())
        if hit_floor or (peak is not None and peak - z >= .030):
            return dict(time_s=round(float(trace['time'][i]), 3), phase=str(trace['phase'][i]),
                        first_free_phase=first_free, right_hand_had_contact=touched,
                        criterion='floor contact' if hit_floor else '30 mm unsupported descent')
        if touched and len(others) == 0:
            if peak is None:
                first_free = str(trace['phase'][i])
            peak = z if peak is None else max(peak, z)
        else:
            peak = first_free = None
    return None


def analyze(root, cohort):
    events = []
    scored_runs = 0
    for score_file in sorted(root.glob(cohort + '-*/onboard-score.json')):
        score = json.loads(score_file.read_text())
        if score['cohort'] != cohort:
            continue
        scored_runs += 1
        if not score['drops']:
            continue
        folder = score_file.parent
        model = mujoco.MjModel.from_xml_path(str(folder / 'scene.xml'))
        with np.load(folder / 'trajectory.npz', allow_pickle=False) as saved:
            trace = {key: saved[key] for key in ('time','qpos','phase','order_index')}
        for index, order in enumerate(score['by_order']):
            if order['drop']:
                timing = first_drop(model, trace, index, order['source'])
                events.append(dict(run=folder.name, source=order['source'], kind=score['kind'],
                                   profile=score['profile'], family=order['family'], stop=order['stop'],
                                   trajectory_sha256=score['provenance']['trajectory_sha256'], timing=timing))
    phases = Counter(event['timing']['phase'] if event['timing'] else 'unresolved' for event in events)
    return dict(cohort=cohort, scored_runs=scored_runs, scored_drops=len(events),
                criterion_phase=phases, drops=events,
                method='First recorded floor contact or 30 mm unsupported descent on the ordered part after hand contact. Floor contact also counts before hand contact. Phase comes from the saved physics frame. A late contact between saved frames can remain unresolved.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('cohort')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    report = analyze(args.results, args.cohort)
    temporary = args.output.with_suffix('.partial')
    temporary.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    temporary.replace(args.output)
    print(report['scored_runs'], report['scored_drops'], dict(report['criterion_phase']))
