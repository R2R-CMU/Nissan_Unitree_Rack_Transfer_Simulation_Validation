"""Per-grasp columns for the insertion-feasibility table (KINEMATIC; no simulation).

trailing_dist_mm: distance from the part's trailing end (min x of the part, slot axis) to the grasp contact centroid,
along the slot axis (part x, roll-90 orientation). holding_moment_Nm: quasi-static moment about the grasp centroid from
the part weight when the part is carried alone (lever = horizontal distance from the centroid to the centre of mass).
max_payload_moment_Nm: the library value (grip_capacity is not run for every grasp).
Usage: grasp_table_columns.py OUT.json
"""
import json, sys
from pathlib import Path
import numpy as np
from trimstack.insert_bench import CANDIDATE_LIB, DOCK_BASE, ROOT
from trimstack.insert_plan import InsertPlanner, ROT_X_90

MASS_KG, G = 0.135, 9.81


def main(argv=None):
    out = Path(argv[0] if argv else sys.argv[1])
    if out.exists():
        sys.exit('choose a new output file')
    pl = InsertPlanner(ROOT, 'D01', DOCK_BASE, torso_align=np.array([-0.2, 0., 0.]),
                       torso_end=np.array([0.85, 0.30, 0.40]), z_c=1.1232)
    lo = np.asarray(pl.lo, float)
    com = np.asarray(pl.com, float)
    rows = []
    for c in json.loads(CANDIDATE_LIB.read_text())['candidates']:
        pts = np.array([k['point_part_m'] for k in c['contacts']], float)
        cen = pts.mean(axis=0)
        trailing = float(cen[0] - lo[0])
        lever = float(np.hypot(*(ROT_X_90 @ (com - cen))[:2]))
        rows.append(dict(grasp=c['id'], trailing_dist_mm=round(1e3 * trailing, 2),
                         holding_moment_Nm=round(MASS_KG * G * lever, 4), lever_mm=round(1e3 * lever, 2),
                         max_payload_moment_Nm=c.get('max_payload_moment_Nm')))
    out.write_text(json.dumps(dict(scope='per-grasp columns (kinematic); holding moment = weight x horizontal lever from grasp centroid to COM',
                                   rows=rows), indent=1))
    print('wrote', out, len(rows))


if __name__ == '__main__':
    main()
