"""Clearance along a 0.22 m pull from the grip, with the hand moving rigidly with the part (UNREVIEWED; offline; no file removal).
Pull p runs from the grip position (0.22) to 0.44 in 11 steps; the part pose is set_part(p) and the wrist target is the grip wrist shifted
by the same -x displacement, same orientation. At each step: IK with the solver margin (HOLD_JMARGIN), joint margin to limits, the
minimum distance from any part geom to any rack geom (mj_geomDistance, 50 mm cutoff). Reports where the arm is at the pull end.
Usage: part3_hold_pull.py WRISTS_JSON OUT   (WRISTS_JSON: list of dict(label, wrist, R))."""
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
P = _c['P']; ik_stance = _c['ik_stance']; set_pull = _c['set_pull']
import mujoco as mj
P.JMARGIN = float(os.environ.get('HOLD_JMARGIN', '0.03'))
M = P.M; D = P.D
names = [mj.mj_id2name(M, mj.mjtObj.mjOBJ_JOINT, j) for j in range(M.njnt)]
arm = [j for j, n in enumerate(names) if n and (n.startswith('waist') or n.startswith('right_shoulder') or n.startswith('right_elbow') or n.startswith('right_wrist'))]
part_g = [g for g in range(M.ngeom) if M.body(M.geom_bodyid[g]).name == 'part_S25']
rack_g = [g for g in range(M.ngeom) if any(k in M.body(M.geom_bodyid[g]).name for k in ('cart', 'target', 'source', 'rack', 'shelf', 'post', 'row')) and M.geom_contype[g] != 0]
wrists = json.load(open(ARGS[1]))
out = []
for w in wrists:
    W0 = np.array(w['wrist']); R0 = np.array(w['R']); rows = []
    for k in range(11):
        p = 0.22 + 0.022 * k
        set_pull(p)
        target = W0 + np.array([-(p - 0.22), 0.0, 0.0])
        st, q = ik_stance(target, R0)
        if q is None:
            rows.append(dict(p=round(p, 3), ik=False)); continue
        D.qpos[:] = q; set_pull(p); D.qpos[:] = q
        D.qpos[P.JQ['part_S25_free']:P.JQ['part_S25_free'] + 3] = (np.array(P.SETTLED['S25']['pos'], float) + [-p, 0, 0])
        D.qpos[P.JQ['part_S25_free'] + 3:P.JQ['part_S25_free'] + 7] = P.SETTLED['S25']['quat_wxyz']
        mj.mj_kinematics(M, D); mj.mj_comPos(M, D)
        margins = {}
        for j in arm:
            if M.jnt_limited[j]:
                lo, hi = M.jnt_range[j]; v = D.qpos[M.jnt_qposadr[j]]
                margins[names[j]] = float(min(v - lo, hi - v))
        mm = min(margins.values())
        best = 1e9; ft = np.zeros(6)
        for g in part_g:
            for h in rack_g:
                dd = mj.mj_geomDistance(M, D, g, h, 0.05, ft)
                if dd < best: best = dd
        rows.append(dict(p=round(p, 3), ik=True, min_joint_margin=round(mm, 4), worst_joint=min(margins, key=margins.get),
                         part_rack_min_mm=round(best * 1e3, 2), margin_ok=bool(mm >= 0.05)))
    out.append(dict(label=w.get('label'), rows=rows))
    print(w.get('label'), [(r['p'], r.get('ik'), r.get('min_joint_margin'), r.get('part_rack_min_mm')) for r in rows][-4:], flush=True)
json.dump(out, open(OUT, 'w'), indent=1, default=float)
