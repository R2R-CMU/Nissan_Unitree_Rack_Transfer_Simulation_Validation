# Calibrated per-frame in-hand dump (policy-side estimator, unchanged) for one run and one calibration draw.
# argv: run_dir cand_id cal_json key out.json   (truth NOT read here)
import sys, json, os
import numpy as np
sys.path.insert(0, '/home/r2r/nissan-dec-wt-inhand-g')
from pathlib import Path
from scipy.spatial.transform import Rotation
from trimstack import inhand as ih
from trimstack.policy import cad_path
root = Path(os.environ['TRIM_ROOT'])
run = Path(sys.argv[1]); cand_id, cal_json, key, out = sys.argv[2:6]
ih.MODEL_FLOOR_MM = 3.0; ih.CORR_FACTOR = 1.0
slot = json.loads((run/'order.json').read_text())['order']['source']
lib = json.loads((run/'library.json').read_text())
c = next(x for x in lib['candidates'] if x['id'] == cand_id)
prior = np.linalg.inv(np.asarray(c['T_part_hand']))
T = np.load(run/'trajectory.npz')
cal = None
CAL = None
frames = sorted(int(p.stem) for p in (run/'hold').glob('*.npz'))
rows = []
for k in frames:
    q = T['qpos'][int(round(k/40))]
    depth = np.load(run/'hold'/f'{k:05d}.npz')['depth']
    r = ih.estimate_in_hand(root, 'wrist_cam', depth, q[7:50], prior, cad_path(root, slot), 0.0, calibration=None)
    rows.append(dict(k=k, t=k/1000., ok=bool(r['ok']), reason=r['reason'],
                     T=(np.asarray(r["T_wrist_part"]).tolist() if r["ok"] else None), Tc=(np.asarray(r["T_candidate"]).tolist() if r.get("T_candidate") is not None else None)))
json.dump(rows, open(out, 'w'))
print(out, len(rows), sum(x['ok'] for x in rows), flush=True)
