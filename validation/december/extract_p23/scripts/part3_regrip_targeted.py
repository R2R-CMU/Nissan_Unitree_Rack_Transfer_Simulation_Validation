"""Targeted re-grip proposals, v4 (UNREVIEWED analysis; no simulation, no engine change).
Families (wrist placed so that the c80 pad contacts meet the pair; the closure then decides):
  W  opposing walls, pair axis y, pinch aperture 0.030-0.045 m (c80 closed pad separation about 36 mm), patterns TI, TIM, IM
  T  opposing faces across the thickness, pair axis z, same aperture, patterns TI, TIM, IM
  B  from below: thumb on an upward face (z>0.6), index on a downward face (z<-0.6), pinch aperture, approach from below, TI
  N  near centre of mass: W/T-type pinch pairs with sites at part-band x in [-0.04, 0.03] (world), pinch aperture, TI/TIM/IM
  H  hook: index and middle on downward faces (z<-0.6), pair 0.060-0.090 m roughly horizontal (|a_z|<0.5), approach from below, IM
  E  edge: thumb on one face and index/middle on the opposite side, pair 0.060-0.090 m, normals opposite, TIM
Pair rules: normal opposition and spanning (both outward normals point away from the other end), normals aligned with the pair
  axis (|n.a| >= 0.8) at both ends for W, T, B, N, E. Not checked: material along the interior of the segment, and seam vertices
  (normals taken from 175 convex pieces; a seam normal may point into a neighbour). Both are open.
LP: lam_outer (coupled 3-D cone, outer halfspaces, exact superset) and lam_inner (inner halfspaces at the estimated covering radius);
  normal force unbounded (LP_NMAX, default 1e4); the maximum normal force of each record is kept.
Levels: 0 no IK, 1 reach but no closure, 2 closes but fails clearance, 3 closes, wrist 10 mm and rack 5 mm, with LP values.
Usage:  part3_regrip_targeted.py PULL N_SITES SEED OUT_JSON
        part3_regrip_targeted.py control        (c80 at 0.085 and a planted fault that closes but violates the wrist rule)
Env as part3_regrip_stance (TRIM_ROOT, TRIM_RUN, TRIM_SETTLED, TRIM_LIB)."""
import sys, os, json, time, hashlib
import numpy as np
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))

def _refuse_inside_root(path):
    """Refuse any output path inside TRIM_ROOT (the protected workcell). Called before the stance import, which chdirs there."""
    root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
    if root and os.path.commonpath([path, root]) == root:
        raise SystemExit('refused: output path %s is inside TRIM_ROOT %s' % (path, root))
MODE = sys.argv[1] if len(sys.argv) > 1 else ''
CONTROL = MODE == 'control'
if not CONTROL:
    pull = float(sys.argv[1]); n_sites = int(sys.argv[2]); seed = int(sys.argv[3]); OUT = os.path.abspath(sys.argv[4])   # resolve BEFORE the import chdirs
    _refuse_inside_root(OUT)
else:
    pull, n_sites, seed, OUT = 0.085, 0, 0, None
sys.path.insert(0, HERE)
import part3_regrip_stance as P          # chdirs to TRIM_ROOT; all output paths are absolute
import mujoco

rng = np.random.default_rng(seed)
ALIGN_W = float(os.environ.get('ALIGN_W', '1000'))
REP = [(-0.40, 1.071, 0.0), (-0.50, 1.071, 0.0), (-0.60, 1.071, 0.0)]
arm_dock = [0.219, 0.212, -0.552, 0.068, 1.263, 0.577, 0.107]
P.set_stance(-0.347, 1.071, 0.0); P.set_part(0.0); P.mj.mj_forward(P.M, P.D)
seedq = P.D.qpos.copy()
for n, v in zip(P.ARM, arm_dock): seedq[P.JQ[n]] = v
seedq[P.JQ[P.WAIST]] = 0.0
T_ph = np.asarray(P.C80['T_part_hand'], float); R_ph = T_ph[:3, :3]; t_ph = T_ph[:3, 3]
cont = {c['digit']: np.asarray(c['point_part_m']) for c in P.C80['contacts']}
grip_part = np.mean(list(cont.values()), axis=0)
g_w = R_ph.T @ (grip_part - t_ph); g_hat = g_w / np.linalg.norm(g_w)
p_w = R_ph.T @ (cont['thumb'] - cont['index']); p_w /= np.linalg.norm(p_w)
U_C80 = (grip_part - t_ph) / np.linalg.norm(grip_part - t_ph)
UP = np.array([0., 0., 1.])
SCRIPT_SHA = {f: hashlib.sha256(open(os.path.join(HERE, f), 'rb').read()).hexdigest()[:16]
              for f in ('part3_regrip_stance.py', 'part3_regrip_targeted.py')}
VERSION = dict(mujoco=mujoco.__version__, python=sys.version.split()[0], script_sha=SCRIPT_SHA, seed=seed, pull=pull,
               n_sites=n_sites, LP_NMAX=P.NMAX, LP_CAP=os.environ.get('LP_CAP', ''), K_dirs=P.K_FRIC, cover_rad=P.COVER_RAD,
               inner_fac=P.INNER_FAC, ALIGN_W=ALIGN_W)

def place(r, fam_axis, u_base, roll_deg, tilt=(0., 0., 0.)):
    u = np.asarray(u_base, float) + np.asarray(tilt, float); u /= np.linalg.norm(u)
    Rr = Rot.align_vectors([fam_axis, u], [p_w, g_hat], weights=[ALIGN_W, 1.])[0]   # pinch axis takes priority (ALIGN_W env; 1 = equal)
    Rr = Rot.from_rotvec(fam_axis * np.radians(roll_deg)) * Rr
    R = Rr.as_matrix()
    return r - R @ g_w, R

def closed_q(pattern, q_open, f):
    qc = q_open.copy()
    for n, v in P.finger_target(pattern, f).items(): qc[P.JQ[n]] = v
    return qc

def stage_a(wrist, R, patterns):
    best = (0, None)
    for st in REP:
        P.set_stance(*st)
        q, ok = P.ik(seedq, wrist, R)
        if not ok: continue
        if best[0] < 1: best = (1, None)
        fm = P.hand_front_margin(q)[0]
        for pat in patterns:
            okc, f, cons, why = P.closure(pat, q)
            if not okc: continue
            qc = closed_q(pat, q, f)
            P.D.qpos[:] = qc; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
            rd = P.rack_penetration(qc)
            nbad = len(P.rack_and_neighbour_clearance(qc))
            rec = dict(stance=st, pattern=pat, front_margin_m=float(fm), rack_min_dist_m=float(rd), rack_bad=nbad,
                       closure_f=float(f), bodies=sorted({c['robot_body'] for c in cons}), n_contacts=len(cons))
            if best[0] < 2: best = (2, rec)
            if nbad > 0 or rd < 0.005 or fm < 0.010: continue
            P.D.qpos[:] = qc; P.mj.mj_kinematics(P.M, P.D); P.mj.mj_comPos(P.M, P.D)
            ctr = np.mean([c['pos'] for c in cons], axis=0)
            com = P.D.xipos[P.PART_BODY].copy()
            lo, _ = P.moment_lambda(cons, com, ctr, mode='outer'); nlo = P.LAST_MAXN[0]
            li, _ = P.moment_lambda(cons, com, ctr, mode='inner')
            rec.update(lam_outer=float(lo), lam_inner=float(li), maxN_outer=float(nlo), cons=cons)
            if best[0] < 3 or best[1].get('lam_outer') is None or lo > best[1]['lam_outer']:
                best = (3, rec)
    return best

def surface(pull_):
    P.set_part(pull_); P.mj.mj_kinematics(P.M, P.D)
    V_all = []; N_all = []
    for g in P.PART_GEOMS:
        did = P.M.geom_dataid[g]
        if did < 0: continue
        va, vn = P.M.mesh_vertadr[did], P.M.mesh_vertnum[did]
        fa, fn = P.M.mesh_faceadr[did], P.M.mesh_facenum[did]
        V = P.M.mesh_vert[va:va+vn].astype(float); F = P.M.mesh_face[fa:fa+fn]
        fnorm = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        vnorm = np.zeros_like(V)
        for k in range(3): np.add.at(vnorm, F[:, k], fnorm)
        vnorm /= np.maximum(np.linalg.norm(vnorm, axis=1, keepdims=True), 1e-12)
        R = P.D.geom_xmat[g].reshape(3, 3)
        V_all.append(V @ R.T + P.D.geom_xpos[g]); N_all.append(vnorm @ R.T)
    return np.vstack(V_all), np.vstack(N_all)

def pair_candidates(Vb, Nb, si, near):
    s, ns = Vb[si], Nb[si]
    d = Vb - s; L = np.linalg.norm(d, axis=1)
    pinch = (L >= 0.030) & (L <= 0.045)
    wide = (L >= 0.060) & (L <= 0.090)
    out = []
    for j in np.where(pinch | wide)[0]:
        a = d[j] / L[j]; nq = Nb[j]
        opp = (ns @ nq) < -0.85 and (d[j] @ ns) < 0 and (-d[j] @ nq) < 0
        if pinch[j] and opp and abs(ns @ a) >= 0.8 and abs(nq @ a) >= 0.8:
            if near: out.append((j, 'N'))
            else:
                if abs(a[1]) > 0.9: out.append((j, 'W'))
                elif abs(a[2]) > 0.9: out.append((j, 'T'))
                if ns[2] > 0.6 and nq[2] < -0.6 and abs(a[2]) > 0.9: out.append((j, 'B'))
        if not near and wide[j] and opp and abs(ns @ a) >= 0.8 and abs(nq @ a) >= 0.8:
            out.append((j, 'E'))
        if not near and wide[j] and ns[2] < -0.6 and nq[2] < -0.6 and abs(a[2]) < 0.5:
            out.append((j, 'H'))
    return out

FAMILY = {'W': ('TI', 'TIM', 'IM'), 'T': ('TI', 'TIM', 'IM'), 'N': ('TI', 'TIM', 'IM'), 'B': ('TI',), 'H': ('IM',), 'E': ('TIM',)}

def run_sweep():
    V, N = surface(pull)
    band = (V[:, 0] >= -0.13) & (V[:, 0] <= -0.01)
    nearb = (V[:, 0] >= -0.04) & (V[:, 0] <= 0.03)
    print('band vertices', int(band.sum()), 'near-COM vertices', int(nearb.sum()), flush=True)
    res = []; t0 = time.time()
    jobs = [(False, np.where(band)[0]), (True, np.where(nearb)[0])]
    for near, idx in jobs:
        Vb, Nb = V[idx], N[idx]
        sites = rng.choice(len(Vb), size=min(n_sites, len(Vb)), replace=False)
        for k, si in enumerate(sites):
            cands = pair_candidates(Vb, Nb, si, near)
            if not cands: continue
            pick = [cands[i] for i in rng.choice(len(cands), size=min(2, len(cands)), replace=False)]
            for j, fam in pick:
                s = Vb[si]; qv = Vb[j]; mid = 0.5 * (s + qv)
                axis = (s - qv) / np.linalg.norm(s - qv)
                base = UP if fam in ('H', 'B') else U_C80
                for tilt in ([0., 0., 0.], [0., 0., 0.4], [0., 0., -0.4], [0., 0.4, 0.], [0., -0.4, 0.]):
                    for roll in (-20., 0., 20.):
                        wrist, R = place(mid, axis, base, roll, tilt)
                        lvl, rec = stage_a(wrist, R, FAMILY[fam])
                        r = dict(site=int(idx[si]), partner=int(idx[j]), fam=fam, near=bool(near), tilt=tilt, roll=roll, level=lvl,
                                 mid=mid.tolist(), pinch_axis=axis.tolist(), span_mm=float(np.linalg.norm(s - qv) * 1e3))
                        if rec is not None:
                            for kk in ('stance', 'pattern', 'front_margin_m', 'rack_min_dist_m', 'rack_bad', 'closure_f', 'bodies', 'n_contacts'):
                                r[kk] = rec[kk]
                            if rec.get('lam_outer') is not None:
                                r.update(lam_outer=rec['lam_outer'], lam_inner=rec['lam_inner'], maxN_outer=rec['maxN_outer'])
                                C = np.array([c['pos'] for c in rec['cons']]); ctr = C.mean(axis=0)
                                lever = P.D.xipos[P.PART_BODY] - ctr
                                r.update(lever_m=float(np.linalg.norm(lever)), needed_Nm=float(np.linalg.norm(np.cross(lever, P.W_VEC))))
                        res.append(r)
            if (k + 1) % 20 == 0:
                print(json.dumps(dict(near=bool(near), sites=k + 1, hands=len(res), secs=round(time.time() - t0, 1))), flush=True)
    return res

def summarise(res):
    import collections
    lev = collections.Counter(r['level'] for r in res)
    print('FINAL pull', pull, 'hands', len(res), 'levels', [lev[i] for i in range(4)], flush=True)
    for fam in sorted({r['fam'] for r in res}):
        R = [r for r in res if r['fam'] == fam]
        L3 = [r for r in R if r['level'] == 3 and 'lam_outer' in r]
        best = max(L3, key=lambda r: r['lam_outer'], default=None)
        print('  family', fam, 'hands', len(R), 'levels', [sum(r['level'] == i for r in R) for i in range(4)],
              'max_outer', round(best['lam_outer'], 3) if best else None,
              'max_inner', round(max(r['lam_inner'] for r in L3), 3) if L3 else None,
              'outer>=1', sum(r['lam_outer'] >= 1 for r in L3),
              'max_N(best)', round(best['maxN_outer'], 1) if best else None, flush=True)

if CONTROL:
    P.set_part(pull); P.mj.mj_kinematics(P.M, P.D)
    Tw = P.part_pose_world(pull)
    s_w = Tw @ np.r_[cont['thumb'], 1.0]; i_w = Tw @ np.r_[cont['index'], 1.0]; mid = 0.5 * (s_w[:3] + i_w[:3])
    axis = (s_w[:3] - i_w[:3]); axis /= np.linalg.norm(axis)
    wrist, R = place(mid, axis, U_C80, 0.0)
    lvl, rec = stage_a(wrist, R, ('TI',))
    if rec is None: raise SystemExit('control: no IK at c80 pose (level %d)' % lvl)
    print('CONTROL c80 pull 0.085: level', lvl, 'closure_f', rec['closure_f'], 'lam_outer', round(rec['lam_outer'], 4),
          'lam_inner', round(rec['lam_inner'], 4), 'maxN', round(rec['maxN_outer'], 1),
          'rack_mm', round(rec['rack_min_dist_m'] * 1e3, 1), 'front_mm', round(rec['front_margin_m'] * 1e3, 1), flush=True)
    # planted fault: c80 at pull 0 (the library grip; wrist 4.6 mm outside the mouth) closes, but the 10 mm wrist rule must refuse it.
    P.set_part(0.0); P.mj.mj_kinematics(P.M, P.D)
    T0 = P.part_pose_world(0.0)
    s0 = T0 @ np.r_[cont['thumb'], 1.0]; i0 = T0 @ np.r_[cont['index'], 1.0]; mid0 = 0.5 * (s0[:3] + i0[:3])
    ax0 = (s0[:3] - i0[:3]); ax0 /= np.linalg.norm(ax0)
    w0, R0 = place(mid0, ax0, U_C80, 0.0)
    lv0, rc0 = stage_a(w0, R0, ('TI',))
    if rc0 is None:
        print('PLANTED FAULT: no IK at pull 0 (level %d)' % lv0, flush=True)
    else:
        print('PLANTED FAULT (c80 at pull 0, wrist inside 10 mm): level', lv0, '(must be 2)', 'closure_f', rc0['closure_f'],
              'front_mm', round(rc0['front_margin_m'] * 1e3, 1), flush=True)
else:
    res = run_sweep()
    json.dump(dict(version=VERSION, records=res), open(OUT, 'w'), indent=1, default=float)
    summarise(res)
