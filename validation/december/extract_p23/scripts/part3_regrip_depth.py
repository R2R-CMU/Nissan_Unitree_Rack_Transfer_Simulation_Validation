"""Closing depth, calibrated squeeze and moment capacity for the closing hands (UNREVIEWED; calculation only, no simulation).
For each level-3 record of a targeted sweep: rebuild the hand (same placement), find first touch with 100 closure steps, then step the
closure in 0.01 steps while the deepest part penetration stays within PEN_MAX (4 mm). At each allowed step:
  - lam_outer / lam_inner of the coupled cone, uncapped normal force;
  - per-finger squeeze S_g = max sum of normal forces that the finger's joint torque limits allow (normal-only LP, joints of the group);
  - lam_jlcap_outer with the normal totals capped at S_g (joint-limit cap: S_g is the largest normal total the joint limits allow; not a measured squeeze);
  - moment about the grip = |(COM - ctr) x W|, and capacity = lam * moment.
Best allowed step is reported separately for the uncapped and the joint-limit-capped case. Every step is kept in 'steps'.
Usage: part3_regrip_depth.py OUT_JSON SWEEP_JSON [SWEEP_JSON ...]     (env as part3_regrip_stance)"""
import sys, os, json
import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation as Rot
import mujoco
OUT = os.path.abspath(sys.argv[1]); SWEEPS = [os.path.abspath(p) for p in sys.argv[2:]]
HERE = os.path.dirname(os.path.abspath(__file__))
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT, _root]) == _root: raise SystemExit('refused: output inside TRIM_ROOT')
sys.path.insert(0, HERE)
# reuse the placement and closed-posture helpers of the targeted script without running its sweep
_src = open(os.path.join(HERE, 'part3_regrip_targeted.py')).read().split('if CONTROL:')[0]
sys.argv = ['x', '0.22', '1', '1', '/dev/null']
_g = {'__file__': os.path.join(HERE, 'part3_regrip_targeted.py')}
exec(compile(_src, 'targeted_head', 'exec'), _g)
P = _g['P']; place = _g['place']; closed_q = _g['closed_q']; seedq = _g['seedq']; UP = _g['UP']; U_C80 = _g['U_C80']
W = P.W_VEC
BODIES = {'thumb': ['right_hand_thumb_0_link', 'right_hand_thumb_1_link', 'right_hand_thumb_2_link'],
          'index': ['right_hand_index_0_link', 'right_hand_index_1_link'],
          'middle': ['right_hand_middle_0_link', 'right_hand_middle_1_link']}
FINGER_BODIES = {b for v in BODIES.values() for b in v}

def squeeze(cons, q):
    """Per-group max total normal force allowed by the joint torque limits (normal-only, torsion ignored). None if unbounded."""
    P.D.qpos[:] = q; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
    out = {}
    Jp = np.empty((3, P.M.nv)); Jr = np.empty((3, P.M.nv))
    for g in ('thumb', 'index', 'middle'):
        cg = [c for c in cons if P.group_of(c['robot_body']) == g]
        if not cg: out[g] = 0.0; continue
        rows = []; lims = []
        for jn in P.FINGER:
            if P.group_of(jn) != g: continue
            dof = P.JD[jn]; row = np.zeros(len(cg))
            for i, c in enumerate(cg):
                P.mj.mj_jac(P.M, P.D, Jp, Jr, c['pos'], P.M.body(c['robot_body']).id)
                row[i] = float(np.dot(Jp[:, dof], c['n']))
            rows.append(row); lims.append(P.FORCE_LIM[jn])
        if not rows: out[g] = None; continue
        A = np.array(rows); lim = np.array(lims)
        Aub = np.vstack([A, -A]); bub = np.concatenate([lim, lim])
        r = linprog(-np.ones(len(cg)), A_ub=Aub, b_ub=bub, bounds=[(0, None)] * len(cg), method='highs')
        out[g] = float(-r.fun) if r.status == 0 else None
    return out

def cons_fingers(qc):
    cons = P.contacts_part(qc)
    return [c for c in cons if c['robot_body'] in FINGER_BODIES]

rows = []
for path in SWEEPS:
    recs = [r for r in json.load(open(path))['records'] if r['level'] == 3 and 'lam_outer' in r]
    pull = {'022': 0.22, '023': 0.23, '020': 0.20}[os.path.basename(path).split('_')[-1].split('.')[0][-3:]]   # part pose of that sweep
    P.set_part(pull); P.mj.mj_kinematics(P.M, P.D)
    for r in recs:
        base = UP if r['fam'] in ('H', 'B') else U_C80
        wrist, Rm = place(np.array(r['mid']), np.array(r['pinch_axis']), base, r['roll'], r['tilt'])
        st = tuple(r['stance']); P.set_stance(*st)
        q, ok = P.ik(seedq, wrist, Rm)
        if not ok: rows.append(dict(file=os.path.basename(path), site=r['site'], fam=r['fam'], error='no IK on rebuild')); continue
        okc, f0, cons0, why = P.closure(r['pattern'], q, n_steps=100)
        if not okc: rows.append(dict(file=os.path.basename(path), site=r['site'], fam=r['fam'], error='closure failed on rebuild: %s' % why)); continue
        best = {'uncapped': None, 'jlcap': None}; steps = []
        f = f0; fmax_ok = None
        while f <= 1.0 + 1e-9:
            qc = closed_q(r['pattern'], q, min(f, 1.0))
            cons = cons_fingers(qc)
            pen = min((c['dist'] for c in cons), default=0.0)
            if pen < -P.PEN_MAX: break
            fmax_ok = min(f, 1.0)
            if cons:
                P.D.qpos[:] = qc; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
                ctr = np.mean([c['pos'] for c in cons], axis=0); com = P.D.xipos[P.PART_BODY].copy()
                mom = float(np.linalg.norm(np.cross(com - ctr, W)))
                lo, _ = P.moment_lambda(cons, com, ctr, mode='outer')
                li, _ = P.moment_lambda(cons, com, ctr, mode='inner')
                S = squeeze(cons, qc)
                caps = {g: v for g, v in S.items() if v is not None}
                lc, _ = P.moment_lambda(cons, com, ctr, mode='outer', caps=caps)
                st_rec = dict(f=round(min(f, 1.0), 3), pen_mm=round(-pen * 1e3, 2), moment_Nm=mom, lam_outer=lo, lam_inner=li,
                              lam_jlcap_outer=lc, S=S, cap_unbounded=[g for g, v in S.items() if v is None],
                              cap_outer_moment=lc * mom, uncapped_moment=lo * mom)
                steps.append(st_rec)
                if best['uncapped'] is None or lo > best['uncapped']['lam_outer']: best['uncapped'] = st_rec
                if best['jlcap'] is None or lc > best['jlcap']['lam_jlcap_outer']: best['jlcap'] = st_rec
            f += 0.01
        first = steps[0] if steps else None
        rows.append(dict(file=os.path.basename(path), site=r['site'], fam=r['fam'], pattern=r['pattern'], stance=st, roll=r['roll'],
                         tilt=r['tilt'], f_first=round(f0, 3), f_max_allowed=fmax_ok, first_touch=first, best_uncapped=best['uncapped'],
                         best_jlcap=best['jlcap'], steps=steps, n_steps=len(steps)))
        b = best['jlcap'] or first
        print(os.path.basename(path), r['fam'], r['pattern'], 'first lam_outer', round(first['lam_outer'], 3) if first else None,
              'best uncapped', round(best['uncapped']['lam_outer'], 3) if best['uncapped'] else None,
              'best jlcap', round(best['jlcap']['lam_jlcap_outer'], 3) if best['jlcap'] else None,
              'S(best)', {k: (round(v, 1) if v is not None else 'unbounded') for k, v in ((b or {}).get('S') or {}).items()}, flush=True)
json.dump(dict(rows=rows), open(OUT, 'w'), indent=1, default=float)
print('wrote', OUT, 'rows', len(rows))
