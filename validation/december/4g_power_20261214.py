# Synthetic power study for the proposed Amendment 4g check (synthetic only; no robot, no MuJoCo, no truth).
# Statistic: N per-pose residual vectors r_i = observed - predicted board offset (3-D, mm). Under H0 each r_i ~ N(0, s^2 I).
# T = N * |mean(r)|^2 / s^2 ~ chi2_3 under H0. Threshold: chi2_3 quantile at alpha = 0.001, fixed before this run.
# Alternative: a shared bias delta (mm) along a random direction, i.e. mean(r) = delta * u.
import numpy as np, json
from scipy.stats import chi2
N = 30
ALPHA = 0.001
thr = chi2.ppf(1 - ALPHA, 3)
rng = np.random.default_rng(4321)
out = {'N': N, 'alpha': ALPHA, 'threshold_T': float(thr), 'sigma_pose_mm': {}}
for s in (1.0, 2.0):
    res = {}
    # H0 false-positive rate
    R0 = rng.normal(0, s, (20000, N, 3))
    T0 = N * np.sum(R0.mean(1) ** 2, 1) / s ** 2
    res['fpr'] = float(np.mean(T0 > thr))
    for d in (2.0, 3.0, 4.0, 5.0):
        u = rng.normal(size=(20000, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True)
        R = rng.normal(0, s, (20000, N, 3)) + d * u[:, None, :]
        T = N * np.sum(R.mean(1) ** 2, 1) / s ** 2
        res[f'power_delta_{int(d)}mm'] = float(np.mean(T > thr))
    out['sigma_pose_mm'][str(s)] = res
    print('sigma', s, {k: round(v, 4) for k, v in res.items()}, flush=True)
json.dump(out, open('/home/r2r/nissan-dev-jyYGkFqE/diag/4g_power.json', 'w'), indent=1)
