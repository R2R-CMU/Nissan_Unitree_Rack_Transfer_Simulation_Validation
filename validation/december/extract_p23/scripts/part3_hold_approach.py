"""Open-pose approach test for one candidate hand (UNREVIEWED; offline static queries; no simulation, no file removal).
For N directions on the sphere, the wrist (same orientation as the candidate) is placed at standoff d (0..80 mm, 10 mm steps) along the
direction, IK is solved, and the open-finger posture is tested for part contact and rack penetration (>= 5 mm clearance) and hand front
margin (>= 10 mm). A direction is 'clear' when every standoff from 80 mm down to 0 is clear (straight-line approach, open posture).
Also reports the open posture at the candidate's own grip wrist (d = 0) and its penetration depth.
Usage: part3_hold_approach.py CAND_JSON INDEX PATTERN T N OUT"""
import sys, os, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [os.path.abspath(a) if a.endswith('.json') else a for a in sys.argv]
OUT = ARGS[-1]
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT, _root]) == _root: raise SystemExit('refused: output inside TRIM_ROOT')
_saved = sys.argv; sys.argv = ['x', 'none', OUT]
_c = {'__file__': os.path.join(HERE, 'part3_regrip_closing.py')}
exec(compile(open(_c['__file__']).read(), 'closing', 'exec'), _c)
sys.argv = _saved
P = _c['P']; init_open = _c['init_open']; part_contacts = _c['part_contacts']; ik_stance = _c['ik_stance']; set_pull = _c['set_pull']
FB = _c['FB']
src = json.load(open(ARGS[1])); idx = int(ARGS[2]); pat = ARGS[3]; t = int(ARGS[4]); N = int(ARGS[5])
rec = src['records'][idx]; set_pull(rec['pull'])
a = [x for x in rec[pat] if x['t'] == t][0]
W0 = np.array(a['wrist']); R0 = np.array(a['R'])

def open_state(w):
    st, q = ik_stance(w, R0)
    if q is None: return dict(ik=False)
    qo = init_open(q, pat)
    P.D.qpos[:] = qo; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
    cons = part_contacts(qo)
    bad = [c for c in cons if c['dist'] < 0]
    pen_mm = float(-min((c['dist'] for c in bad), default=0.0) * 1e3)
    fm = float(P.hand_front_margin(qo)[0]); rd = float(P.rack_penetration(qo))
    P.D.qpos[:] = qo; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
    clear = (len(bad) == 0) and rd >= 0.005 and fm >= 0.010
    bodies = sorted({c['robot_body'] for c in bad})
    return dict(ik=True, clear=bool(clear), pen_mm=round(pen_mm, 2), n_bad=len(bad), bodies=bodies, front_mm=round(fm * 1e3, 1), rack_mm=round(rd * 1e3, 1))

d0 = open_state(W0)
# Fibonacci sphere directions
k = np.arange(N) + 0.5
phi = np.arccos(1 - 2 * k / N); th = np.pi * (1 + 5 ** 0.5) * k
U = np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], axis=1)
standoffs = [0.08, 0.07, 0.06, 0.05, 0.04, 0.03, 0.02, 0.01]
dirs = []
for u in U:
    path = []
    ok_all = True
    for s in standoffs:
        st = open_state(W0 + s * u)
        path.append(dict(d_mm=s * 1e3, **{kk: vv for kk, vv in st.items() if kk != 'bodies'}))
        if not st.get('clear'):
            ok_all = False; break
    dirs.append(dict(u=u.round(4).tolist(), straight_clear_80_to_10mm=ok_all, n_checked=len(path), last=path[-1]))
n_ok = sum(1 for x in dirs if x['straight_clear_80_to_10mm'])
best_reach = max([x['last']['d_mm'] for x in dirs if x['last'].get('clear')], default=None)
json.dump(dict(index=idx, pattern=pat, t=t, pull=rec['pull'], grip_open_state=d0, directions=n_ok, of=N, dirs=dirs), open(OUT, 'w'), indent=1, default=float)
print(dict(grip_open_state=d0, directions_clear_80_to_10mm=n_ok, of=N, reach_mm_clear_best=best_reach), flush=True)
