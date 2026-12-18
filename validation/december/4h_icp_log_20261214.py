# Dev-only diagnostic (no rule change). Re-runs the estimator via inhand_diag.py on one run's hold frames and logs:
# refusal reason, inliers, inlier fraction, final ICP pose error vs truth (evaluator), and an evaluator-only
# visibility covariate: fraction of front-facing CAD samples placed at the TRUE pose that have an observed depth point within 3 mm.
# argv: run_dir cand_id out.json
import sys, json, os
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
sys.path.insert(0, '/home/r2r/nissan-dev-Y2M37VsH/diag')
sys.path.insert(0, '/home/r2r/nissan-dec-wt-inhand-g')
import inhand_diag as ih
from trimstack.policy import cad_path
from trimstack.vision import _cad
root = Path(os.environ['TRIM_ROOT'])
run = Path(sys.argv[1]); cand_id, out = sys.argv[2], sys.argv[3]
slot = json.loads((run/'order.json').read_text())['order']['source']
lib = json.loads((run/'library.json').read_text())
c = next(x for x in lib['candidates'] if x['id'] == cand_id)
prior = np.linalg.inv(np.asarray(c['T_part_hand']))
T = np.load(run/'trajectory.npz')
tr = {x['k']: x for x in json.load(open(run/'in_hand_truth.json'))}
path = cad_path(root, slot)
V, N, _ = _cad(path)
rows = []
for k in sorted(tr):
    idx = int(round(k/40))
    if idx >= len(T['qpos']):
        continue
    q = T['qpos'][idx]
    depth = np.load(run/'hold'/f'{k:05d}.npz')['depth']
    ih.DIAG.clear()
    r = ih.estimate_in_hand(root, 'wrist_cam', depth, q[7:50], prior, path, 0.0, calibration=None)
    row = dict(k=k, reason=r['reason'], inliers=r.get('inliers'), inlier_fraction=r.get('inlier_fraction'),
               residual_mm=r.get('residual_mm'), points=r.get('points'))
    Tt = np.eye(4); Tt[:3,:3] = np.asarray(tr[k]['truth_R']); Tt[:3,3] = np.asarray(tr[k]['truth_t_m'])
    if 'R' in ih.DIAG:
        Tf = np.eye(4); Tf[:3,:3] = ih.DIAG['R']; Tf[:3,3] = ih.DIAG['t']
        row['final_err_mm'] = float(np.linalg.norm((Tf[:3,3]-Tt[:3,3])*1000))
        row['final_err_deg'] = float(np.degrees(np.linalg.norm(Rotation.from_matrix(Tf[:3,:3].T@Tt[:3,:3]).as_rotvec())))
        row['fit_scores'] = ih.DIAG['fit_scores']
    if 'P_full' in ih.DIAG:
        cc = ih.DIAG['c']; P = ih.DIAG['P_full']
        X = V @ Tt[:3,:3].T + Tt[:3,3]; Nw = N @ Tt[:3,:3].T
        keep = np.einsum('ij,ij->i', Nw, cc - X) > 0
        Xf = X[keep]
        dist, _ = cKDTree(P).query(Xf, distance_upper_bound=0.003)
        row['visible_fraction_evaluator'] = float(np.isfinite(dist).mean()) if len(Xf) else 0.0
        row['front_samples'] = int(len(Xf))
    rows.append(row)
    json.dump(rows, open(out, 'w'))
print(out, len(rows), flush=True)
