"""Per-shift wrist-camera calibration X, Sigma_X for the in-hand estimate (Amendments 4c, 4e).

The procedure is the registered Amendment 4e one: 30 greedy-spread board poses, AX=XB (PARK), a
leave-one-pose-out QA (median 1.5 mm, max 3.0 mm), up to 3 attempts, and covariance inflation.
The calibration is produced once per shift, before the trial, by this module, and the engine loads it.

Policy input (calibration.json): X, cov, QA statistics, attempt index, inflation, the wrist-model hash.
It holds no seed, no truth and no simulator state. Evaluator-only file (calibration_eval.json): the
draw seed and the error against the simulated camera, which is the truth. The policy never reads it.

Usage (dev only): TRIM_ROOT and TRIM_RUNS as usual, then
  python -m trimstack.inhand_calibration OUTDIR DRAW
"""
import json, sys, math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

from .job import ROOT, sha
from .motion import observe_qpos
from . import handeye as he
from . import handeye_sim as hs
from .inhand_study import build_wrist_root

SCHEMA = 'inhand_calibration/1'
PROCEDURE = 'Amendment 4e: N=30 greedy poses, AX=XB PARK, LOO QA 1.5/3.0 mm, up to 3 attempts, covariance inflation'
SIGMA_PX = 0.382          # measured corner noise (Amendment 4d), dev
POSE_PERTURB = 0.8        # rad (Amendment 4e)
N_POSES = 30
MAX_ATTEMPTS = 3
POLICY_KEYS = {'schema', 'procedure', 'attempts_used', 'qa', 'inflation', 'X', 'cov', 'wrist_approach_sha'}


def check_calibration(d):
    """Validate a policy-visible calibration record. Refuses anything without a passing QA or with extra keys."""
    if not isinstance(d, dict) or set(d) != POLICY_KEYS or d['schema'] != SCHEMA:
        raise ValueError('Calibration record has an unexpected schema')
    if d['qa'].get('passed') is not True:
        raise ValueError('Calibration did not pass its QA')
    X = np.asarray(d['X'], float)
    cov = np.asarray(d['cov'], float)
    if X.shape != (4, 4) or cov.shape != (6, 6) or not np.isfinite(X).all() or not np.isfinite(cov).all():
        raise ValueError('Invalid calibration matrices')
    if not np.allclose(X[:3, :3].T @ X[:3, :3], np.eye(3), atol=1e-6) or not np.allclose(X[3], [0, 0, 0, 1]):
        raise ValueError('X is not a rigid transform')
    if not np.allclose(cov, cov.T, atol=1e-12) or np.linalg.eigvalsh(cov).min() < -1e-12:
        raise ValueError('Invalid covariance')
    return d


def load_calibration(path):
    """Read and validate calibration.json. Returns the arrays the estimator uses (X, cov) and the record."""
    d = check_calibration(json.loads(Path(path).read_text()))
    return dict(X=np.asarray(d['X'], float), cov=np.asarray(d['cov'], float), record=d)


def produce(out, draw):
    """Run the 4e procedure on the wrist-camera model of ROOT. Writes calibration.json and calibration_eval.json."""
    out = Path(out)
    vroot = build_wrist_root(out / 'wrist_root')
    q0 = np.asarray(observe_qpos(vroot, 'S13'))[7:50]
    attempts, final = [], None
    for r in range(MAX_ATTEMPTS):
        seed = draw + 1000 * r
        res = hs.simulate_board(vroot, q0, seed, he.TAG_SIZE_M, SIGMA_PX, n_poses=N_POSES, pert=POSE_PERTURB)
        if not res['ok']:
            attempts.append(dict(attempt=r, seed=seed, ok=False, reason=res['reason'])); continue
        qa = he.loo_qa(res['W'], res['C'])
        pred = float(np.sqrt(np.trace(res['cov'][:3, :3])) * 1000.)
        infl = max(1., qa['rms_mm'] / pred)
        attempts.append(dict(attempt=r, seed=seed, ok=True, qa=qa, inflation=infl,
                             err_t_mm=float(res['err_t_norm_mm']), err_r_deg=float(res['err_r_deg']),
                             residual=res['residual'], spread_min_deg=float(res['spread_min_deg'])))
        if qa['passed']:
            final = dict(attempt=r, res=res, qa=qa, infl=infl)
            break
    if final is None:
        save_json(out / 'calibration_eval.json', dict(verdict='FAIL', attempts=attempts))
        raise SystemExit('calibration failed QA on every attempt')
    qa = final['qa']
    policy = dict(schema=SCHEMA, procedure=PROCEDURE, attempts_used=final['attempt'] + 1,
                  qa=dict(median_mm=qa['median_mm'], max_mm=qa['max_mm'], rms_mm=qa['rms_mm'], passed=True),
                  inflation=final['infl'], X=final['res']['X'].tolist(),
                  cov=(final['res']['cov'] * final['infl'] ** 2).tolist(),
                  wrist_approach_sha=sha(vroot / 'approach.xml'))
    check_calibration(policy)
    save_json(out / 'calibration.json', policy)
    save_json(out / 'calibration_eval.json', dict(verdict='PASS', draw=draw, final_seed=draw + 1000 * final['attempt'],
              attempts=attempts, err_t_mm=float(final['res']['err_t_norm_mm']), err_r_deg=float(final['res']['err_r_deg']),
              note='Evaluator only. Truth error of X against the simulated camera. Not read by the policy.'))
    return policy


def save_json(path, data):
    Path(path).write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit('usage: python -m trimstack.inhand_calibration OUTDIR DRAW')
    produce(sys.argv[1], int(sys.argv[2]))
