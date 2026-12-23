"""Re-grip sampler on top of part3_regrip_stance (analysis only; UNREVIEWED).
Usage: part3_regrip_sample.py PULL N_AIMED N_RANDOM SEED OUT_JSON   (env as in part3_regrip_stance)
Per hand pose: stance grid scan (reach, closure for TI/TIM/IM, front rule, rack/neighbour collision, moment lambda).
Furthest filter passed is recorded per hand: 0 none, 1 reach, 2 closure, 3 front/collision, 4 moment (lambda >= 1)."""
import sys, json, time, os
OUT_ABS = os.path.abspath(sys.argv[5])   # resolve before the stance import chdirs to TRIM_ROOT
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([OUT_ABS, _root]) == _root:
    raise SystemExit('refused: output path %s is inside TRIM_ROOT %s' % (OUT_ABS, _root))
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import part3_regrip_stance as P

pull = float(sys.argv[1]); n_aim = int(sys.argv[2]); n_rand = int(sys.argv[3]); seed = int(sys.argv[4]); out = OUT_ABS
rng = np.random.default_rng(seed)
arm_dock = [0.219, 0.212, -0.552, 0.068, 1.263, 0.577, 0.107]
P.set_stance(-0.347, 1.071, 0.0); P.set_part(0.0); P.mj.mj_forward(P.M, P.D)
seedq = P.D.qpos.copy()
for n, v in zip(P.ARM, arm_dock): seedq[P.JQ[n]] = v
seedq[P.JQ[P.WAIST]] = 0.0
# c80 reference: grip centre and wrist orientation in the part frame
c80_grip_part = np.mean([np.asarray(c['point_part_m']) for c in P.C80['contacts']], axis=0)
Tc = np.asarray(P.C80['T_part_hand'], float)
v_w = Tc[:3, :3].T @ (c80_grip_part - Tc[:3, 3]); v_w /= np.linalg.norm(v_w)
P.set_part(pull)
Tp = P.part_pose_world(pull)
pts = P.part_surface_x(pull, -0.13, -0.01)
if len(pts) == 0:
    raise SystemExit('no part surface in band')
REP = [(-0.40, 1.071, 0.0), (-0.50, 1.071, 0.0), (-0.60, 1.071, 0.0)]   # stage A: representative stances
def stage_a(wrist, R, seedq):
    """Fast screen: 3 stances, closure for TI, TIM, IM; returns (level, best record)."""
    best = (0, None)
    for st in REP:
        P.set_stance(*st)
        q, ok = P.ik(seedq, wrist, R)
        if not ok:
            continue
        if best[0] < 1: best = (1, None)
        fm, fg = P.hand_front_margin(q); rd = P.rack_penetration(q)
        lvl = 1
        for pat in ('TI', 'TIM', 'IM'):
            cl = P.closure(pat, q)
            if not cl[0]: continue
            cons = cl[2]
            lvl = max(lvl, 2)
            nbad = len(P.rack_and_neighbour_clearance(q))
            clear = fm >= P.CLEAR_MIN and rd >= 0 and nbad == 0
            if not clear:
                if best[0] < 2 or best[1] is None:
                    best = (2, dict(stance=st, pattern=pat, front_margin_m=float(fm), rack_min_dist_m=rd, lam=None, q=q, cons=cons, rack_bad=nbad, failed='clearance'))
                continue
            lvl = max(lvl, 3)
            lam, lpm = P.moment_lambda(cons, P.D.xipos[P.PART_BODY].copy(), np.mean([c['pos'] for c in cons], axis=0))
            rec = dict(stance=st, pattern=pat, front_margin_m=float(fm), rack_min_dist_m=rd, lam=lam, q=q, cons=cons)
            if lam >= 1.0:
                lvl = 4
            if best[1] is None or lvl > best[0] or (lvl == best[0] and lam > best[1]['lam']):
                best = (lvl, rec)
        if best[0] < lvl and best[1] is None:
            best = (lvl, None)
    return best

res = []
t0 = time.time()
kinds = ['aim'] * n_aim + ['rand'] * n_rand
for i, kind in enumerate(kinds):
    site = pts[rng.integers(len(pts))]
    if kind == 'aim':   # approach from the robot side along +x, tilt up to about 30 deg (c80 approaches along +x)
        u = np.array([-1.0, rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6)]); u /= np.linalg.norm(u)
    else:
        u = rng.normal(size=3); u[0] = -abs(u[0]) - 0.2; u /= np.linalg.norm(u)
    d = rng.uniform(0.09, 0.18)
    wrist = site + d * u
    if kind == 'aim':
        a = (site - wrist); a /= np.linalg.norm(a)
        Ra = Rot.align_vectors([a], [v_w])[0]
        Ra = Rot.from_rotvec(a * rng.uniform(-np.pi, np.pi)) * Ra
    else:
        Ra = Rot.random(random_state=int(rng.integers(1 << 31)))
    R = Ra.as_matrix()
    lvl, rec = stage_a(wrist, R, seedq)
    out_rec = dict(i=i, kind=kind, site=site.tolist(), wrist=wrist.tolist(), level=lvl)
    if rec is not None and rec.get('failed'):
        out_rec.update({k: rec[k] for k in ('stance', 'pattern', 'front_margin_m', 'rack_min_dist_m', 'rack_bad', 'failed')})
        C = np.array([c['pos'] for c in rec['cons']]); out_rec['grip_centre_front_mm'] = float(-C.mean(axis=0)[0] * 1e3)
    if lvl == 4 and rec is not None:
        # stage B: full stance grid for hands that passed stage A to moment
        P.set_stance(*rec['stance'])
        rows = P.hand_stance_scan([rec['pattern']], wrist, R, seedq)
        n_reach = sum(1 for r in rows if r.get('reach'))
        n_pass = sum(1 for r in rows if r.get('reach') and r.get('closure') and r.get('front_margin_m', -1) >= P.CLEAR_MIN
                     and r.get('rack_min_dist_m', -1) >= 0 and r.get('rack_bad', 1) == 0 and r.get('lambda', 0) >= 1.0)
        out_rec.update(stance_reach_of_315=n_reach, stance_pass_of_315=n_pass, pattern=rec['pattern'], lam=float(rec['lam']),
                       front_margin_m=rec['front_margin_m'], rack_min_dist_m=rec['rack_min_dist_m'])
        C = np.array([c['pos'] for c in rec['cons']]); ctr = C.mean(axis=0)
        lever = P.D.xipos[P.PART_BODY] - ctr
        out_rec.update(n_contacts=len(rec['cons']), lever_m=float(np.linalg.norm(lever)),
                       needed_Nm=float(np.linalg.norm(np.cross(lever, P.W_VEC))),
                       grip_centre_front_mm=float(-ctr[0] * 1e3),
                       separation_x_m=float(C[:, 0].max() - C[:, 0].min()),
                       opposing=bool(P.opposing(rec['cons'])))
        out_rec['available_Nm'] = out_rec['lam'] * out_rec['needed_Nm']
    res.append(out_rec)
    if (i + 1) % 100 == 0:
        print(json.dumps(dict(done=i + 1, of=len(kinds), secs=round(time.time() - t0, 1), levels=np.bincount([r['level'] for r in res], minlength=5).tolist())), flush=True)
json.dump(dict(pull=pull, n=len(res), seed=seed, records=res), open(out, 'w'), indent=1)
lv = np.bincount([r['level'] for r in res], minlength=5)
print('FINAL pull', pull, 'n', len(res), 'levels 0..4', lv.tolist(), 'reach>=1', int(sum(lv[1:])), 'closure>=2', int(sum(lv[2:])),
      'clear+collision>=3', int(sum(lv[3:])), 'moment>=4', int(lv[4]), flush=True)
