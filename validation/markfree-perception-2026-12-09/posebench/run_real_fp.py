"""Thin wrapper around /home/r2r/.local/share/r2r-foundationpose/run_posebench.py (unchanged). It runs the runner's
main() as-is and additionally records each returned pose (camera frame) so robot-relative error can be scored.
Usage: run_real_fp.py --poses <poses.json> <runner args...>   (e.g. --out rows.json --prior seat --warmup files...)
"""
import os, sys, json
FP = '/home/r2r/.local/share/r2r-foundationpose'
POSES_OUT = None
argv = sys.argv[1:]
if argv[:1] == ['--poses']:
    POSES_OUT = os.path.abspath(argv[1]); argv = argv[2:]
sys.path.insert(0, FP)
import numpy as np
import run_posebench as rp  # noqa: E402  (module import only sets cache env and sys.path)
os.chdir(rp.FP_DIR)
sys.path.insert(0, rp.FP_DIR)
import estimater  # noqa: E402  (same module object the runner imports inside main())

CUR = {'f': None}
POSES = {}
_load = rp.load_sample
def load_wrap(path):
    CUR['f'] = os.path.abspath(path); return _load(path)
rp.load_sample = load_wrap
_reg = estimater.FoundationPose.register
def reg_wrap(self, *a, **kw):
    pose = _reg(self, *a, **kw)
    P = np.asarray(pose, dtype=np.float64).reshape(4, 4)
    if np.isfinite(P).all():
        POSES[CUR['f']] = P.tolist()
    return pose
estimater.FoundationPose.register = reg_wrap

sys.argv = [sys.argv[0]] + argv
try:
    rp.main()
finally:
    if POSES_OUT:
        with open(POSES_OUT + '.tmp', 'w') as fh:
            json.dump(POSES, fh, allow_nan=False)
        os.replace(POSES_OUT + '.tmp', POSES_OUT)
