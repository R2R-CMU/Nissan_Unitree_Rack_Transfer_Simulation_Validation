# Evaluator-side 4e: N=30 board calibration with leave-one-pose-out QA, up to 2 retries, covariance inflation.
# Truth (X_true) is used only to report the final error; QA and inflation use sensor data only.
import sys, json
import numpy as np
sys.path.insert(0, '/home/r2r/nissan-dec-wt-inhand-fix')
import trimstack.handeye_sim as hs
import trimstack.handeye as he
from trimstack.motion import observe_qpos
from trimstack.job import ROOT
from scipy.spatial.transform import Rotation
SLOT = sys.argv[1] if len(sys.argv) > 1 else 'S13'
q0 = np.asarray(observe_qpos(ROOT, SLOT))[7:50]
sig = 0.382
out = {'slot': SLOT, 'sigma_px': sig, 'N': 30, 'pert': 0.8, 'qa': {'median_mm': 1.5, 'max_mm': 3.0}, 'draws': {}}
for k in range(5000, 5010):
    attempts = []; final = None
    for r in range(3):
        res = hs.simulate_board(ROOT, q0, k + 1000 * r, 0.06, sig, n_poses=30, pert=0.8)
        if not res['ok']:
            attempts.append(dict(retry=r, ok=False, reason=res['reason'])); continue
        qa = he.loo_qa(res['W'], res['C'])
        pred = float(np.sqrt(np.trace(res['cov'][:3, :3])) * 1000.)
        infl = max(1., qa['rms_mm'] / pred)
        err_t = float(res['err_t_norm_mm']); err_r = float(res['err_r_deg'])
        a = dict(retry=r, ok=True, qa=qa, loo_pred_rms_mm=pred, inflation=infl, err_t_mm=err_t, err_r_deg=err_r,
                 spread_min_deg=float(res['spread_min_deg']), cond=res['cond'], residual=res['residual'],
                 n_poses=res['n_poses'])
        attempts.append(a)
        if qa['passed']:
            final = dict(X=res['X'].tolist(), cov=(res['cov'] * infl ** 2).tolist(), err_t_mm=err_t, err_r_deg=err_r,
                         retry=r, infl=infl, spread_min_deg=float(res['spread_min_deg']))
            break
    verdict = 'PASS' if final else 'FAIL'
    out['draws'][str(k)] = dict(verdict=verdict, retries=(len(attempts) - 1) if final is None else final['retry'],
                                attempts=attempts, final=final)
    print(k, verdict, 'attempts', len(attempts), ('err_t %.2f err_r %.3f infl %.2f' % (final['err_t_mm'], final['err_r_deg'], final['infl'])) if final else '', flush=True)
    json.dump(out, open(f'calib4e_{SLOT}.json', 'w'))
# draws file for offline re-evaluation (passing draws only)
json.dump({'draws': {k: dict(X=v['final']['X'], cov=v['final']['cov']) for k, v in out['draws'].items() if v['final']}},
          open(f'calib4e_draws_{SLOT}.json', 'w'))
print('done')
