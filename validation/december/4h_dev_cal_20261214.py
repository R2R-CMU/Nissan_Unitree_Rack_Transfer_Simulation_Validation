# Dev-range 4e-style calibration for one slot posture (evaluator-side simulation; truth used only for reporting).
# argv: worktree_root slot key_lo key_hi out.json
import sys, json
import numpy as np
sys.path.insert(0, sys.argv[1])
import trimstack.handeye_sim as hs
import trimstack.handeye as he
from trimstack.motion import observe_qpos
from trimstack.job import ROOT
SLOT = sys.argv[2]; lo, hi = int(sys.argv[3]), int(sys.argv[4]); out_path = sys.argv[5]
q0 = np.asarray(observe_qpos(ROOT, SLOT))[7:50]
sig = 0.382
out = {}
for k in range(lo, hi):
    rec = None
    for r in range(3):
        res = hs.simulate_board(ROOT, q0, k + 1000 * r, 0.06, sig, n_poses=30, pert=0.8)
        if not res['ok']:
            continue
        qa = he.loo_qa(res['W'], res['C'])
        pred = float(np.sqrt(np.trace(res['cov'][:3, :3])) * 1000.)
        infl = max(1., qa['rms_mm'] / pred)
        if qa['passed']:
            Tb = he._mean_pose([w @ res['X'] @ c for w, c in zip(res['W'], res['C'])])
            rec = dict(retry=r, X=res['X'].tolist(), cov=(res['cov'] * infl ** 2).tolist(),
                       T_base_A=Tb.tolist(), err_t_mm=float(res['err_t_norm_mm']), err_r_deg=float(res['err_r_deg']),
                       qa=qa, infl=infl)
            break
    out[str(k)] = dict(verdict='PASS' if rec else 'FAIL', final=rec)
    print(k, out[str(k)]['verdict'], ('%.2f %.3f' % (rec['err_t_mm'], rec['err_r_deg'])) if rec else '', flush=True)
    json.dump(out, open(out_path, 'w'))
print('done')
