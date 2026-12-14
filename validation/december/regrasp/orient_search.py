"""Hand-orientation search beyond the library for a near-COM grasp on part1 (short trim) at S13.

Offline geometry only. No physics trial. For each site (part x of the contact centroid, withdrawal w) and each
hand orientation in a parametric family, enumerate Dex3 digit configurations (thumb, index, middle on a joint grid),
keep the digit groupings that can pinch the part across y or z, solve the wrist translation so that the pads sit on
the part surface (pad centre at its radius from the surface, contact centroid at the site x), then check:
  reach (wrist world x <= -0.010), arm IK from the S13 dock (trimstack _Arm.solve), arm/hand clearance to the
  source/target rack (>10 mm), floor margin (>50 mm), and the wrench LP lambda (wlp.py, same conventions as
  near_com_lp.py).

Part surface: the outer visual surface (watertight) is sampled densely with a fixed seed and queried with a KD-tree,
because trimesh proximity needs rtree (not installed). Accuracy is about half the sample spacing (~0.5 mm); pads are
accepted at |residual| < 0.6 mm. Hand links are NOT checked against the part (only the pads are on the surface).
Rack clearance is recorded twice: over all right-arm/hand geoms (clear_rack_mm) and excluding the geoms of the digits
that are not in the grasp group (clear_rack_nonunused_mm). The latter is a bound: if it is <= 10 mm, no stow pose for the
unused digits can pass that candidate.

Usage: TRIM_ROOT=/home/r2r/nissan_workcell_2026-12-13 TRIM_RUNS=<private run dir> python -B orient_search.py [--quick]
Writes orient_search.json next to this script.
"""
import os, sys, json, time, itertools
import numpy as np
import trimesh
import mujoco
from pathlib import Path
from scipy.spatial import cKDTree
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
TRIM = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'trimstack'))
sys.path.insert(0, TRIM)
os.chdir(HERE)  # capacity.caps_for reads hand_pads.json from the working directory

import capacity as C
import grid as Gd
import hand_model as H
from wlp import max_scale, gravity_target, G
import motion as M

QUICK = '--quick' in sys.argv
ROOT = Path(C.ROOT)
RUNS = os.environ['TRIM_RUNS']
if os.path.realpath(RUNS) == '/home/r2r/nissan-dec-runs':
    raise SystemExit('set TRIM_RUNS to a private run dir')

# ---------------- scene ----------------
pl = [p for p in json.load(open(ROOT / 'scene.json'))['placements'] if p['slot'] == 'S13'][0]
w_, x_, y_, z_ = pl['quat']
Rp = np.array([[1-2*(y_*y_+z_*z_), 2*(x_*y_-z_*w_), 2*(x_*z_+y_*w_)],
               [2*(x_*y_+z_*w_), 1-2*(x_*x_+z_*z_), 2*(y_*z_-x_*w_)],
               [2*(x_*z_-y_*w_), 2*(y_*z_+x_*w_), 1-2*(x_*x_+y_*y_)]])
POS = np.array(pl['pos'], float)
PLACE_X = POS[0]
part = C.PARTS['part1']
COM_P = np.array(part['com_m'], float)
M_PART = part['mass_kg']
vis = trimesh.load(str(ROOT / 'parts/part1/visual.stl'), force='mesh')
np.random.seed(0)
SAMPLES, FID = trimesh.sample.sample_surface_even(vis, 300000)
SN = vis.face_normals[FID]
KD = cKDTree(SAMPLES)
RS = C.quat2mat(C.SRC_Q['part1'])
assert np.allclose(RS, Rp, atol=1e-6), 'S13 placement rotation differs from source rotation'

def pos_w(w):
    return POS + np.array([-w, 0., 0.])

def sdf_world(pts_w, w):
    """Signed distance (positive outside) from world points to part1 at withdrawal w, plus outward normal and surface point (world)."""
    pw = pos_w(w)
    q = (pts_w - pw) @ Rp            # part frame: Rp.T @ (p - pw), row-wise
    dist, idx = KD.query(q)
    s = SAMPLES[idx]; n = SN[idx]
    v = q - s
    sign = np.sign(np.einsum('ij,ij->i', v, n) + 1e-12)
    return sign * dist, (s @ Rp.T) + pw, n @ Rp.T

# ---------------- digit configurations ----------------
ranges = {j: H.m.jnt_range[H.mujoco.mj_name2id(H.m, H.mujoco.mjtObj.mjOBJ_JOINT, j)] for j in H.HAND_J}
def digit_table(dig, levels):
    joints = H.DIGIT_J[dig]
    combos = list(itertools.product(levels, repeat=len(joints)))
    pts, rad = [], None
    for c in combos:
        q = {j: 0.0 for j in H.HAND_J}
        for j, f in zip(joints, c):
            lo, hi = ranges[j]
            q[j] = lo + f * (hi - lo)
        out, _, _ = H.fk(q)
        pts.append(out[dig]['p_wrist']); rad = out[dig]['r']
    return np.array(pts), rad, [dict(zip(joints, [float(ranges[j][0] + f*(ranges[j][1]-ranges[j][0])) for j, f in zip(joints, c)])) for c in combos]

LV_T = [0.2, 0.5, 0.8] if not QUICK else [0.35, 0.8]
LV_F = [0.0, 0.25, 0.5, 0.75, 1.0] if not QUICK else [0.0, 0.6, 1.0]
PT, RT, QT = digit_table('thumb', LV_T)
PI, RI, QI = digit_table('index', LV_F)
PM, RM, QM = digit_table('middle', LV_F)
DIG = {'thumb': (PT, RT, QT), 'index': (PI, RI, QI), 'middle': (PM, RM, QM)}
print('digit configs thumb %d index %d middle %d' % (len(PT), len(PI), len(PM)), flush=True)

# ---------------- orientation family (wrist frame -> world) ----------------
def frame(e_deg, psi_deg, phi_deg):
    """Hand x (digit direction) elevation e (negative = pointing down), yaw psi about world z, roll phi about x."""
    e, psi, phi = np.deg2rad([e_deg, psi_deg, phi_deg])
    a = np.array([np.cos(e)*np.cos(psi), np.cos(e)*np.sin(psi), np.sin(e)])
    zw = np.array([0., 0., 1.])
    c0 = zw - (zw @ a) * a
    if np.linalg.norm(c0) < 1e-6:
        c0 = np.array([np.cos(psi), np.sin(psi), 0.])
    c0 /= np.linalg.norm(c0)
    zh = np.cos(phi)*c0 + np.sin(phi)*np.cross(a, c0)
    yh = np.cross(zh, a)
    return np.column_stack([a, yh, zh])

E_VALS = [-90, -70, -50, -30, -10, 0, 10, 20]
PSI_VALS = [-30, -15, 0, 15, 30]
PHI_VALS = list(range(0, 360, 15))
if QUICK:
    E_VALS, PSI_VALS, PHI_VALS = [-90, -40, 0], [0], list(range(0, 360, 45))
ORIENT = [(e, p, f, frame(e, p, f)) for e in E_VALS for p in PSI_VALS for f in PHI_VALS]

# ---------------- sites ----------------
X_SITES = [-0.08, -0.06, -0.04, -0.02, 0.0, 0.02]
W_SITES = [0.0, 0.02, 0.04]
if QUICK:
    X_SITES, W_SITES = [-0.06, 0.0], [0.0, 0.04]

def section_width(x_part, axis):
    """Part width along axis through the COM line at part x (visual mesh ray pair), or None."""
    cy, cz = COM_P[1], COM_P[2]
    if axis == 'y':
        a = Gd.hit_first(vis.triangles, vis.face_normals, np.array([x_part, cy-0.5, cz]), np.array([0, 1., 0]))
        b = Gd.hit_first(vis.triangles, vis.face_normals, np.array([x_part, cy+0.5, cz]), np.array([0, -1., 0]))
    else:
        a = Gd.hit_first(vis.triangles, vis.face_normals, np.array([x_part, cy, cz-0.5]), np.array([0, 0, 1.]))
        b = Gd.hit_first(vis.triangles, vis.face_normals, np.array([x_part, cy, cz+0.5]), np.array([0, 0, -1.]))
    if a is None or b is None:
        return None
    return float(np.linalg.norm(a[0] - b[0]))

# ---------------- groupings ----------------
GROUPS = [
    ('pinch thumb-index', ['thumb'], ['index']),
    ('pinch thumb-middle', ['thumb'], ['middle']),
    ('pinch index-middle', ['index'], ['middle']),
    ('thumb-over index+middle-under couple', ['thumb'], ['index', 'middle']),
]

# ---------------- arm / rack model ----------------
arm = M._Arm(ROOT)
start = M.dock_qpos(ROOT, 'S13')
m_app = arm.m
RACK_BODIES = {'source_cart', 'target_cart'}
rack_geoms = [g for g in range(m_app.ngeom) if m_app.body(m_app.geom_bodyid[g]).name in RACK_BODIES]
def _in_right_arm(bid):
    while bid != 0:
        if m_app.body(bid).name == 'right_shoulder_pitch_link':
            return True
        bid = m_app.body_parentid[bid]
    return False
robot_geoms = [g for g in range(m_app.ngeom) if _in_right_arm(m_app.geom_bodyid[g])]
floor_gid = m_app.geom('floor').id
fing_adr = {j: m_app.jnt_qposadr[mujoco.mj_name2id(m_app, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in H.HAND_J}

def clearance_pergeom(q):
    """Per right-arm/hand geom: (body name, min distance to rack, distance to floor). Pair distances capped at 0.1."""
    arm.d.qpos[:] = q
    mujoco.mj_forward(m_app, arm.d)
    fr = np.zeros(6)
    out = []
    for g in robot_geoms:
        dr = 0.1
        for r in rack_geoms:
            dd = mujoco.mj_geomDistance(m_app, arm.d, g, r, 0.1, fr)
            if dd < dr:
                dr = dd
        df = mujoco.mj_geomDistance(m_app, arm.d, g, floor_gid, 0.1, fr)
        out.append((m_app.body(m_app.geom_bodyid[g]).name, dr, df))
    return out


def clearance(q):
    """Min robot-to-rack distance and min robot-to-floor distance (m). Pair distances capped at 0.1."""
    arm.d.qpos[:] = q
    mujoco.mj_forward(m_app, arm.d)
    dr, df = 0.1, 0.1
    fr = np.zeros(6)
    for g in robot_geoms:
        if g == floor_gid:
            continue
        dd = mujoco.mj_geomDistance(m_app, arm.d, g, floor_gid, 0.1, fr)
        df = min(df, dd)
        for r in rack_geoms:
            dd = mujoco.mj_geomDistance(m_app, arm.d, g, r, 0.1, fr)
            if dd < dr:
                dr = dd
    return dr, df

def set_fingers(q, cfg):
    q = q.copy()
    for j, v in cfg.items():
        q[fing_adr[j]] = v
    return q

# ---------------- search ----------------
CAPS = Gd.caps_for('part1')
results = []
stats = dict(combos=0, reach_fail=0, dir_fail=0, span_fail=0, surf_fail=0, surf_ok=0, ik_fail=0, ik_ok=0,
             clear_fail=0, floor_fail=0, geo_pass=0, lp_run=0)
T_START = time.time()
GRAV_TURN = [(C.Ry(th) @ RS).T @ np.array([0, 0, -G]) for th in np.linspace(-1.45, 1.45, 15)]
GRAV_SRC = RS.T @ np.array([0, 0, -G])

def grid_vectors(digits, Vs):
    """Broadcast each digit's pad vectors (n_d,3) over the combo grid; returns dict d -> array (..., 3) and grid shape."""
    K = len(digits)
    shape = tuple(len(Vs[d]) for d in digits)
    out = {}
    for k, d in enumerate(digits):
        sh = [1]*K; sh[k] = shape[k]
        out[d] = Vs[d].reshape(sh + [3])
    return out, shape

def group_mean(out, names, shape):
    return np.mean(np.stack(np.broadcast_arrays(*[out[d] for d in names]), axis=0), axis=0)

for site_x in X_SITES:
    for w in W_SITES:
        c_w = PLACE_X - w + site_x          # world x of the contact centroid
        pw = pos_w(w)
        com_w = Rp @ COM_P + pw
        WD = {}
        for wax, e in [('y', [0, 1., 0]), ('z', [0, 0, 1.])]:
            pdir = Rp.T @ np.array(e)
            k = int(np.argmax(np.abs(pdir)))
            WD[wax] = None if k == 0 else section_width(site_x, 'y' if k == 1 else 'z')
        for (e, psi, phi, R) in ORIENT:
            Vs = {'thumb': PT @ R.T, 'index': PI @ R.T, 'middle': PM @ R.T}   # pad vectors, world-relative to wrist
            for gname, A, B in GROUPS:
                digits = A + B
                out, shape = grid_vectors(digits, Vs)
                stats['combos'] += int(np.prod(shape))
                allmean = np.mean(np.stack(np.broadcast_arrays(*[out[d] for d in digits]), axis=0), axis=0)
                ga = group_mean(out, A, shape); gb = group_mean(out, B, shape)
                D = ga - gb
                nD = np.linalg.norm(D, axis=-1)
                reach = allmean[..., 0] >= c_w + 0.010
                span_ok = (nD >= 0.02) & (nD <= 0.18)
                ok_axis = {}
                for ax, ev in [('y', np.array([0, 1., 0])), ('z', np.array([0, 0, 1.]))]:
                    ok_axis[ax] = (np.abs(D @ ev) >= np.cos(np.deg2rad(20)) * nD) & (WD[ax] is not None)
                rmean = np.mean([DIG[d][1] for d in digits])
                gap_y = np.abs(nD - ((WD['y'] or 0) + 2*rmean)) <= 0.012
                gap_z = np.abs(nD - ((WD['z'] or 0) + 2*rmean)) <= 0.012
                stats['reach_fail'] += int(np.sum(~reach))
                cand_y = reach & span_ok & ok_axis['y'] & gap_y
                cand_z = reach & span_ok & ok_axis['z'] & gap_z & ~cand_y
                stats['dir_fail'] += int(np.sum(reach & span_ok & ~(ok_axis['y'] | ok_axis['z'])))
                for ax, mask in [('y', cand_y), ('z', cand_z)]:
                    for idx_t in np.argwhere(mask):
                        idx = dict(zip(digits, [int(v) for v in idx_t]))
                        vecs = np.array([Vs[d][idx[d]] for d in digits])
                        rad = np.array([DIG[d][1] for d in digits])
                        mean_v = vecs.mean(axis=0)
                        def resid(t, vecs=vecs, rad=rad, c_w=c_w, w=w):
                            pts = t[None, :] + vecs
                            sd, _, _ = sdf_world(pts, w)
                            return np.r_[sd - rad, pts[:, 0].mean() - c_w]
                        t0 = np.array([c_w - mean_v[0], com_w[1] - mean_v[1], com_w[2] - mean_v[2]])
                        sol = least_squares(resid, t0, xtol=1e-10, ftol=1e-10, gtol=1e-10, max_nfev=200)
                        if np.max(np.abs(sol.fun)) > 0.0006:
                            stats['surf_fail'] += 1
                            continue
                        t = sol.x
                        pts = t[None, :] + vecs
                        sd, sp_w, nout_w = sdf_world(pts, w)
                        ia = [i for i, d in enumerate(digits) if d in A]; ib = [i for i, d in enumerate(digits) if d in B]
                        na = nout_w[ia].mean(axis=0); nb = nout_w[ib].mean(axis=0)
                        if na @ nb > -0.3:
                            stats['surf_fail'] += 1
                            continue
                        stats['surf_ok'] += 1
                        if t[0] > -0.010:
                            stats['reach_fail'] += 1
                            continue
                        cfg = {}
                        for d in ['thumb', 'index', 'middle']:
                            cfg.update(DIG[d][2][idx[d]] if d in idx else DIG[d][2][-1])
                        rec = dict(site_x=site_x, w_mm=round(w*1000), family=gname, e_deg=e, psi_deg=psi, phi_deg=phi,
                                   axis=ax, digits=digits, combo=[idx[d] for d in digits],
                                   wrist_world=[round(float(v), 4) for v in t],
                                   wrist_x_mm=round(float(t[0])*1000, 1),
                                   clear_to_front_mm=round(-(float(t[0]) + 0.010)*1000, 1),
                                   sep_pad_mm=round(float(nD[tuple(idx_t)])*1000, 1),
                                   W_axis_mm=round(WD[ax]*1000, 1),
                                   resid_mm=round(float(np.max(np.abs(sol.fun)))*1000, 3))
                        try:
                            qi = arm.solve(start.copy(), t, R)
                        except M.Unreachable as ex:
                            stats['ik_fail'] += 1
                            rec.update(ik='fail: ' + str(ex))
                            results.append(rec)
                            continue
                        stats['ik_ok'] += 1
                        qf = set_fingers(qi, cfg)
                        try:
                            arm.ff(qf)
                            ff_ok, ff_note = True, ''
                        except M.Unreachable as ex:
                            ff_ok, ff_note = False, str(ex)
                        pg = clearance_pergeom(qf)
                        dr = min(p[1] for p in pg); df = min(p[2] for p in pg)
                        unused = ['right_hand_%s_' % d for d in ['thumb', 'index', 'middle'] if d not in digits]
                        dr_nu = min([p[1] for p in pg if not any(p[0].startswith(u) for u in unused)] + [0.1])
                        rec.update(ik='ok', ff_ok=ff_ok, ff_note=ff_note, clear_rack_mm=round(dr*1000, 1),
                                   clear_rack_nonunused_mm=round(dr_nu*1000, 1), floor_mm=round(df*1000, 1))
                        if dr <= 0.010:
                            stats['clear_fail'] += 1
                        if df <= 0.050:
                            stats['floor_fail'] += 1
                        if dr > 0.010 and df > 0.050 and ff_ok:
                            stats['geo_pass'] += 1
                            cts_base = [dict(p=(sp_w[i] - pw) @ Rp, n=(-nout_w[i]) @ Rp, dig=digits[i]) for i in range(len(digits))]
                            pref = np.mean([c['p'] for c in cts_base], axis=0)
                            lam = {}
                            for fric, (mu, mut) in [('spec', (0.65, 0.002)), ('sim', (1.7, 0.015))]:
                                for mode in ['limit', 'cmd']:
                                    caps = CAPS[mode]
                                    cts = [dict(p=c['p'], n=c['n'], mu=mu, mu_t=mut, Nmax=caps[c['dig']]) for c in cts_base]
                                    src = max_scale(cts, pref, gravity_target(M_PART, COM_P, pref, GRAV_SRC))[0]
                                    turn = min(max_scale(cts, pref, gravity_target(M_PART, COM_P, pref, g))[0] for g in GRAV_TURN)
                                    lam['%s_%s' % (fric, mode)] = dict(src=round(src, 3), turn_min=round(turn, 3))
                            stats['lp_run'] += 1
                            rec['lambda'] = lam
                        results.append(rec)
        print('site x %+.2f w %d mm done, %.0f s, surf_ok %d, geo_pass %d' % (site_x, w*1000, time.time()-T_START, stats['surf_ok'], stats['geo_pass']), flush=True)


print('stats', stats)
json.dump(dict(stats=stats, results=results, note='lambda: turn_min is min over 15 part pitch angles; src is at S13'),
          open(os.path.join(HERE, 'orient_search.json' if not QUICK else 'orient_search_quick.json'), 'w'), indent=1, default=float)
print('wrote results', len(results), 'time %.0f s' % (time.time()-T_START))
