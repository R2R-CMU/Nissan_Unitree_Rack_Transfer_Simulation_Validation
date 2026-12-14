# Amendment 4f dump: re-runs the unchanged per-frame estimator on the recorded hold frames and saves, for each frame,
# the frame time k/1000 s, the accepted flag, the reason and the estimate T_wrist_part (accepted frames only).
# Truth is NOT read here; the evaluator (4f_eval.py) compares the saved estimates with truth afterwards.
# argv: run_dir cand_id mode(cal:KEY|ext:SEED|none) out.json
import sys, json
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
run_s, cand_id, mode, out = sys.argv[1:5]
code = '/home/r2r/nissan-dec-wt-inhand-fix'
sys.path.insert(0, code)
from trimstack import inhand as ih
from trimstack.policy import cad_path
import os
root = Path(os.environ['TRIM_ROOT'])
ih.MODEL_FLOOR_MM = 3.0; ih.CORR_FACTOR = 1.0
run = Path(run_s)
slot = json.loads((run/'order.json').read_text())['order']['source']
lib = json.loads((run/'library.json').read_text())
c = next(x for x in lib['candidates'] if x['id'] == cand_id)
prior = np.linalg.inv(np.asarray(c['T_part_hand']))
T = np.load(run/'trajectory.npz')
E = None; CAL = None
if mode.startswith('ext:'):
    rng = np.random.default_rng(int(mode.split(':')[1]))
    tr = rng.uniform(-.002, .002, 3)
    rv = np.radians(rng.uniform(-.5, .5, 3))
    E = np.eye(4); E[:3, :3] = Rotation.from_rotvec(rv).as_matrix(); E[:3, 3] = tr
elif mode.startswith('cal:'):
    cal = json.load(open('/home/r2r/nissan-dev-jyYGkFqE/diag/calib4e_draws.json'))['draws'][mode[4:]]
    CAL = dict(X=cal['X'], cov=cal['cov'])
elif mode != 'none':
    raise SystemExit('bad mode')
frames = sorted(int(p.stem) for p in (run/'hold').glob('*.npz'))
assert len(frames) == 70, len(frames)
rows = []
for k in frames:
    q = T['qpos'][int(round(k/40))]
    depth = np.load(run/'hold'/f'{k:05d}.npz')['depth']
    r = ih.estimate_in_hand(root, 'wrist_cam', depth, q[7:50], prior, cad_path(root, slot), 0.0,
                            extrinsic_error=E, calibration=CAL)
    rows.append(dict(k=k, t=k/1000., ok=bool(r['ok']), reason=r['reason'],
                     T=(np.asarray(r['T_wrist_part']).tolist() if r['ok'] else None),
                     sigma_t_mm=r.get('sigma_t_mm'), sigma_r_deg=r.get('sigma_r_deg')))
Path(out).write_text(json.dumps(rows))
print(out, len(rows), sum(x['ok'] for x in rows), flush=True)
