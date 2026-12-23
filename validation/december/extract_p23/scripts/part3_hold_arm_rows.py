"""Arm margin (0.05 rad) for the placements that passed the robustness test (UNREVIEWED; read-only; no file removal).
Reads a robustness JSON, rebuilds the wrist of every passing row (W0 + dw, R0 rotated by drot), solves IK, and reports the minimum
waist/right-arm joint margin to its range and whether it is >= 0.05 rad.
Usage: part3_hold_arm_rows.py ROBUST_JSON CAND_JSON INDEX PATTERN T OUT"""
import sys, os, json
import numpy as np
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [os.path.abspath(a) if a.endswith('.json') else a for a in sys.argv]
OUT = ARGS[-1]
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT, _root]) == _root: raise SystemExit('refused: output inside TRIM_ROOT')
_saved = sys.argv; sys.argv = ['x', 'none', OUT]
_c = {'__file__': os.path.join(HERE, 'part3_regrip_closing.py')}
exec(compile(open(_c['__file__']).read(), 'closing', 'exec'), _c)
sys.argv = _saved
P = _c['P']; ik_stance = _c['ik_stance']; set_pull = _c['set_pull']; close_per_finger = _c['close_per_finger']; clearance_and_lambda = _c['clearance_and_lambda']
JM = float(os.environ.get('HOLD_JMARGIN', '0.03')); P.JMARGIN = JM   # IK joint margin used by the solver (module global)
import mujoco as mj
M = P.M; D = P.D
rob = json.load(open(ARGS[1]))
src = json.load(open(ARGS[2])); idx = int(ARGS[3]); pat = ARGS[4]; t = int(ARGS[5])
rec = src['records'][idx]; set_pull(rec['pull'])
a = [x for x in rec[pat] if x['t'] == t][0]
W0 = np.array(a['wrist']); R0 = np.array(a['R'])
names = [mj.mj_id2name(M, mj.mjtObj.mjOBJ_JOINT, j) for j in range(M.njnt)]
arm = [j for j, n in enumerate(names) if n and (n.startswith('waist') or n.startswith('right_shoulder') or n.startswith('right_elbow') or n.startswith('right_wrist'))]
out = []
for r in rob['rows']:
    if not r.get('pass'): continue
    w = W0 + np.array(r['dw_mm']) * 1e-3
    Rn = Rot.from_rotvec(np.radians(r['drot_deg'])).as_matrix() @ R0
    _, q = ik_stance(w, Rn)
    if q is None: out.append(dict(i=r['i'], ik=False)); continue
    ok, why, qa, touched = close_per_finger(q, pat)
    margins = {}
    for j in arm:
        if M.jnt_limited[j]:
            lo, hi = M.jnt_range[j]; v = qa[M.jnt_qposadr[j]]
            margins[names[j]] = float(min(v - lo, hi - v))
    mm = min(margins.values())
    clear, lam, _info = clearance_and_lambda(qa) if ok else (None, None, None)
    out.append(dict(i=r['i'], ik=True, jmargin_solver=JM, closes=bool(ok), clear=(None if clear is None else bool(clear)), lam=lam,
                    min_margin_rad=round(mm, 4), worst=min(margins, key=margins.get), ok_margin_0p05=bool(mm >= 0.05)))
n_ok = sum(1 for x in out if x.get('ok_margin_0p05'))
json.dump(dict(rows=out, passing_rows=len(out), margin_ok=n_ok), open(OUT, 'w'), indent=1, default=float)
print(dict(jmargin_solver=JM, passing_rows=len(out), margin_ok_0p05=n_ok), [(x.get('min_margin_rad'), x.get('closes'), x.get('clear'), x.get('lam')) for x in out], flush=True)
