"""Wrist-convention sanity check for library grasp candidates (kinematic, no physics).

For each candidate contact the generator's skin point (part frame) is mapped into the wrist/hand frame by two
conventions and compared with the nearest vertex of that digit's collision meshes at the posture used for the
contact (open + closure_fraction * (close - open)).
  A: x_hand = inv(T_part_hand) @ x_part   (T_part_hand maps hand coordinates into part coordinates)
  B: x_hand = T_part_hand @ x_part        (the opposite convention, control)
Hand frame = right_wrist_yaw_link body frame (the grasp generator's stated wrist).
Usage: python -B tools/insert_study/wrist_convention_check.py --root ROOT --lib LIB.json [--lib ...] --out DIR
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial import cKDTree

ap = argparse.ArgumentParser()
ap.add_argument('--root', required=True)
ap.add_argument('--lib', action='append', required=True)
ap.add_argument('--out', required=True)
a = ap.parse_args()
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from trimstack.motion import _model   # approach model (arm and hands)

m = _model(Path(a.root))
d = mj.MjData(m)
WRIST = m.body('right_wrist_yaw_link').id
DIGIT_PREFIX = {'thumb': 'right_hand_thumb_', 'index': 'right_hand_index_', 'middle': 'right_hand_middle_'}
# digit mesh vertices in the wrist frame, per digit, computed after kinematics at a posture
def digit_vertices(q, digit):
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    Tw = np.eye(4); Tw[:3, :3] = d.xmat[WRIST].reshape(3, 3); Tw[:3, 3] = d.xpos[WRIST]
    Tinv = np.linalg.inv(Tw)
    pts = []
    for g in range(m.ngeom):
        bname = m.body(m.geom_bodyid[g]).name
        if not bname.startswith(DIGIT_PREFIX[digit]) or not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        if m.geom_type[g] != mj.mjtGeom.mjGEOM_MESH:
            continue
        mid = m.geom_dataid[g]
        adr, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        V = m.mesh_vert[adr:adr + n].astype(float)
        Rg = d.geom_xmat[g].reshape(3, 3); Pg = d.geom_xpos[g]
        Wl = V @ Rg.T + Pg                      # world
        pts.append((Tinv[:3, :3] @ Wl.T + Tinv[:3, 3:4]).T)   # wrist frame
    return np.concatenate(pts)

def posture(c, frac):
    q = np.zeros(m.nq)
    # arm and torso left at the zero posture: only the hand joints matter for the wrist-frame vertex check
    o, cl = c['open'], c['close']
    for k in o:
        j = m.joint(k).qposadr[0]
        q[j] = o[k] + frac * (cl[k] - o[k])
    return q

rows = []
for lib in a.lib:
    cands = json.loads(Path(lib).read_text())['candidates']
    for c in cands:
        Tph = np.asarray(c['T_part_hand'], float)
        TphI = np.linalg.inv(Tph)
        rec = dict(id=c['id'], contacts=[])
        for h in c['contacts']:
            digit = h['digit']
            x_part = np.asarray(h['skin_point_m'], float)
            q = posture(c, h['closure_fraction'])
            V = digit_vertices(q, digit)
            tree = cKDTree(V)
            dA = tree.query((TphI[:3, :3] @ x_part + TphI[:3, 3]))[0]
            dB = tree.query((Tph[:3, :3] @ x_part + Tph[:3, 3]))[0]
            rec['contacts'].append(dict(digit=digit, closure_fraction=h['closure_fraction'],
                                        skin_error_mm=h.get('skin_error_mm'),
                                        vertex_dist_A_mm=round(float(dA) * 1e3, 2), vertex_dist_B_mm=round(float(dB) * 1e3, 2)))
        rows.append(rec)
        print(c['id'], [(r['digit'], r['vertex_dist_A_mm'], r['vertex_dist_B_mm']) for r in rec['contacts']], flush=True)
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
(out / 'wrist_convention.json').write_text(json.dumps(rows, indent=1))
A = [r['vertex_dist_A_mm'] for x in rows for r in x['contacts']]
B = [r['vertex_dist_B_mm'] for x in rows for r in x['contacts']]
print('contacts', len(A), 'A median/max mm', float(np.median(A)), float(np.max(A)), 'B median/max mm', float(np.median(B)), float(np.max(B)))
