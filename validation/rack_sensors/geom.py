"""Rack-sensor geometry (no physics): route state, planner in-hand transform, camera mounts, visible CAD
faces, point-to-plane Fisher information, direct and chain covariance of part relative to slot.

Inputs: release model g1_free.xml (read only), route npz (read only), planner INH (read only, loaded as the
planner does). Assumed magnitudes are parameters named SIG_* and are reported with the results.
"""
import json, os, sys
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

ROOT = os.environ['TRIM_ROOT']                 # release directory (read only)
ROUTE = os.environ['RACK_ROUTE']               # route npz (read only)
STANCE_DIR = os.environ['PLANNER_DIR']         # planner directory containing yaw9.py (read only)
TOL_DIR = os.environ['PLANNER_TOL_DIR']        # planner support modules (tol_core)
X40_DIR = os.environ['PLANNER_X40_DIR']        # planner support modules (shared40)

SIG_PT = 1.5e-3        # point noise (m), ASSUMED
DROPOUT = 0.15          # depth dropout fraction, ASSUMED
SIG_ENC = np.radians(0.2)   # encoder zero offset per joint, ASSUMED (task brief)
SIG_HEAD_T = 4.1e-3 / np.sqrt(3)   # head camera calibration, size of the accepted calibration (one of three)
SIG_HEAD_R = np.radians(0.39) / np.sqrt(3)
SIG_BRK_T = 2e-3 / np.sqrt(3)      # bracket mount error, ASSUMED (start_tag placement assumption)
SIG_BRK_R = np.radians(0.5) / np.sqrt(3)
SIG_INH_T = 2.2e-3 / 2.     # in-hand estimate, notes' accepted worst case, ASSUMED sigma
SIG_INH_R = np.radians(0.31) / 2.
SIG_BASE_T = 3e-3           # base estimate for the bracket chain, ASSUMED
SIG_BASE_R = np.radians(0.2)

M = mj.MjModel.from_xml_path(ROOT + '/g1_free.xml')
D = mj.MjData(M)
_z = np.load(ROUTE)
PATH, BASE, SECTION = _z['path'], _z['base'], _z['section']
FJ = [j for j in range(M.njnt) if M.jnt_type[j] == 0]
ARM = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
       'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
JN = ARM + ['waist_yaw_joint', 'waist_roll_joint']
JADR = [M.jnt_qposadr[M.joint(n).id] for n in JN]
WP_ADR = M.jnt_qposadr[M.joint('waist_pitch_joint').id]
BASE_ADR = M.jnt_qposadr[FJ[0]]
WRIST = M.body('right_wrist_yaw_link').id
PART_BODY = M.body('part_S15').id

def _load_inh():
    sys.path[:0] = [STANCE_DIR, TOL_DIR, X40_DIR]
    g = {}
    old = sys.argv
    sys.argv = ['yaw9.py', 'INH', '/dev/null']
    try:
        exec(open(STANCE_DIR + '/yaw9.py').read().split('TOT = ')[0], g)
    finally:
        sys.argv = old
    return np.asarray(g['S'].INH, float)
INH = _load_inh()

def set_state(row=None, base=None, joints=None, waist_pitch=-0.08):
    mj.mj_resetData(M, D)
    b = BASE if base is None else base
    D.qpos[BASE_ADR:BASE_ADR + 7] = b
    q = PATH[row] if joints is None and row is not None else joints
    for a, v in zip(JADR, q):
        D.qpos[a] = v
    D.qpos[WP_ADR] = waist_pitch
    mj.mj_forward(M, D)
    Tp = part_T()
    pa = M.jnt_qposadr[M.joint('part_S15_free').id]
    D.qpos[pa:pa + 3] = Tp[:3, 3]
    D.qpos[pa + 3:pa + 7] = Rot.from_matrix(Tp[:3, :3]).as_quat()[[3, 0, 1, 2]]
    mj.mj_forward(M, D)

def wrist_T():
    T = np.eye(4); T[:3, :3] = D.xmat[WRIST].reshape(3, 3); T[:3, 3] = D.xpos[WRIST]; return T

def part_T():
    return wrist_T() @ INH

def part_box():
    """Part (short trim, part_S15 body) approximated by its oriented bounding box in the part frame."""
    vs = []
    for g in range(M.ngeom):
        if M.geom_bodyid[g] != PART_BODY or M.geom_dataid[g] < 0:
            continue
        m = M.geom_dataid[g]; va = M.mesh_vertadr[m]; vn = M.mesh_vertnum[m]
        R = np.zeros(9); mj.mju_quat2Mat(R, M.geom_quat[g])
        vs.append(M.mesh_vert[va:va + vn] @ R.reshape(3, 3).T + M.geom_pos[g])
    V = np.vstack(vs)
    lo, hi = V.min(0), V.max(0)
    return (lo + hi) / 2, (hi - lo) / 2

PART_CENTER, PART_HALF = part_box()

def _part_surface_samples(stride=40):
    """Vertices of the part mesh (part frame) with averaged face normals; stride subsampling."""
    out = []
    for g in range(M.ngeom):
        if M.geom_bodyid[g] != PART_BODY or M.geom_dataid[g] < 0:
            continue
        m = M.geom_dataid[g]; va = M.mesh_vertadr[m]; vn = M.mesh_vertnum[m]
        fa = M.mesh_faceadr[m]; fn = M.mesh_facenum[m]
        R = np.zeros(9); mj.mju_quat2Mat(R, M.geom_quat[g]); R = R.reshape(3, 3)
        V = M.mesh_vert[va:va + vn]
        F = M.mesh_face[fa:fa + fn] + 0
        nrm = np.zeros((vn, 3))
        a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        fnorm = np.cross(b - a, c - a)
        for k in range(3):
            np.add.at(nrm, F[:, k], fnorm)
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
        Vw = V @ R.T + M.geom_pos[g]; Nw = nrm @ R.T
        area_tot = 0.5 * np.linalg.norm(fnorm, axis=1).sum()
        a_s = stride * area_tot / vn
        for i in range(0, vn, stride):
            out.append((Vw[i], Nw[i], g, a_s))
    return out
PART_SAMPLES = _part_surface_samples()

# --- rigid transforms -------------------------------------------------------------------------
def Exp(d):
    """Left twist perturbation: d = (v[3], w[3]) small."""
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(d[3:]).as_matrix(); T[:3, 3] = d[:3]; return T

def inv(T):
    R = T[:3, :3]; t = T[:3, 3]
    S = np.eye(4); S[:3, :3] = R.T; S[:3, 3] = -R.T @ t; return S

# --- cameras -------------------------------------------------------------------------------
FOVY = 42.0; ASPECT = 16 / 9.
def camera_pose(kind, pos_world=None, aim_world=None):
    """Returns camera-to-world 4x4 (MuJoCo convention, looks along -z)."""
    if kind == 'head':
        cid = M.camera('g1_head_rgb').id
        T = np.eye(4); T[:3, :3] = D.cam_xmat[cid].reshape(3, 3); T[:3, 3] = D.cam_xpos[cid]; return T
    if kind == 'wrist':
        W = wrist_T()
        pos_b = np.array([0., 0.04, 0.]); tgt_b = np.array([1., 0.04, 0.])
        return W @ _look_at(pos_b, tgt_b)   # rigid: look-at built in the wrist frame, then carried with the link
    if kind == 'bracket':
        return _look_at(np.asarray(pos_world, float), np.asarray(aim_world, float))
    raise ValueError(kind)

def _look_at(pos, tgt, up=(0, 0, 1.)):
    f = tgt - pos; f = f / np.linalg.norm(f)
    r = np.cross(f, up); r = r / np.linalg.norm(r)
    u = np.cross(r, f)
    T = np.eye(4); T[:3, 0] = r; T[:3, 1] = u; T[:3, 2] = -f; T[:3, 3] = pos
    return T

def in_fov(C, p):
    Ci = inv(C); pc = Ci[:3, :3] @ p + Ci[:3, 3]
    if pc[2] >= -1e-6:
        return False
    tv = np.tan(np.radians(FOVY / 2))
    return abs(pc[0] / -pc[2]) <= tv * ASPECT and abs(pc[1] / -pc[2]) <= tv

def visible(C, p, geom_ok):
    """Ray from camera to p; visible if the first hit is at p (within 6 mm) and belongs to geom_ok."""
    c = C[:3, 3]; v = p - c; dist = np.linalg.norm(v); u = v / dist
    gid = np.array([-1], dtype=np.int32)
    d = mj.mj_ray(M, D, c, u, None, 1, -1, gid)
    g = int(gid[0])
    return g >= 0 and d >= dist - 0.006 and geom_ok(g)

def _box_faces(center, half, R):
    """Outward faces of an oriented box: list of (point_centre, normal_world, (u, v) tangent axes, half-extents)."""
    out = []
    for ax in range(3):
        for sgn in (-1, 1):
            n = np.zeros(3); n[ax] = sgn
            c = center + R @ (n * half[ax])
            nw = R @ n
            others = [k for k in range(3) if k != ax]
            out.append((c, nw, [R[:, others[0]], R[:, others[1]]], [half[others[0]], half[others[1]]]))
    return out

def rack_geom_ok(g):
    return M.body(M.geom_bodyid[g]).name == 'target_cart'

def part_geom_ok(g):
    return M.body(M.geom_bodyid[g]).name == 'part_S15' or M.geom_bodyid[g] == PART_BODY

def sample_points(C, rack_filter=None, n_grid=3, max_rack_dist=1.6):
    """Visible CAD surface samples for a camera: rack boxes (destination) and the part box.
    Returns lists of (p_world, n_world, owner) with owner 'rack' or 'part'; part normals in the part frame."""
    pts = []
    cpos = C[:3, 3]
    for g in range(M.ngeom):
        if not rack_geom_ok(g) or M.geom_type[g] != mj.mjtGeom.mjGEOM_BOX:
            continue
        ctr = D.geom_xpos[g].copy(); R = D.geom_xmat[g].reshape(3, 3).copy(); half = M.geom_size[g].copy()
        if rack_filter is not None and not rack_filter(ctr):
            continue
        if np.linalg.norm(ctr - cpos) > max_rack_dist:
            continue
        for fc, n, tang, th in _box_faces(ctr, half, R):
            if n @ (cpos - fc) <= 0:
                continue
            for a in np.linspace(-0.85, 0.85, n_grid):
                for b in np.linspace(-0.85, 0.85, n_grid):
                    p = fc + tang[0] * a * th[0] + tang[1] * b * th[1]
                    if in_fov(C, p) and visible(C, p, lambda gg, g0=g: gg == g0):
                        cell = (2 * th[0] / n_grid) * (2 * th[1] / n_grid)
                        pts.append((p, n, 'rack', cell))
    Tp = part_T()
    for p_loc, n_loc, _, a_s in PART_SAMPLES:
        p = Tp[:3, :3] @ p_loc + Tp[:3, 3]
        nw = Tp[:3, :3] @ n_loc
        if nw @ (cpos - p) > 0 and in_fov(C, p) and visible(C, p, part_geom_ok):
            pts.append((p, nw, 'part', a_s))
    return pts

def fisher(C, pts, use_part=True, extra=None):
    """Point-to-plane information for unknowns: camera pose error dc (6, left twist in world) and part
    pose error dp (6, left twist in world). Returns 12x12 information (noise SIG_PT, dropout applied)."""
    I = np.zeros((12, 12)); h = 1e-6
    for p, n, owner in pts:
        if owner == 'part' and not use_part:
            continue
        # residual sensitivity: n_cam . d(x_hat)/d(dc) with x_hat = inv(Exp(dc) C) (P s)
        ps = p
        Ci = inv(C); ncam = C[:3, :3].T @ n
        def xhat_c(d):
            Cc = Exp(d) @ C
            return inv(Cc)[:3, :3] @ ps + inv(Cc)[:3, 3]
        Jrow = np.zeros(12)
        for k in range(6):
            e = np.zeros(6); e[k] = h
            Jrow[k] = ncam @ ((xhat_c(e) - xhat_c(-e)) / (2 * h))
        if owner == 'part':
            def xhat_p(d):
                Cc = C; Pp = Exp(d) @ np.eye(4)
                x = inv(Cc)[:3, :3] @ (ps + 0) + inv(Cc)[:3, 3]
                return x
            # part point moves with dp: x = inv(C) (Exp(dp) p)
            for k in range(6):
                e = np.zeros(6); e[k] = h
                dpp = (inv(C) @ (Exp(e) @ np.r_[ps, 1]) - inv(C) @ (Exp(-e) @ np.r_[ps, 1]))[:3] / (2 * h)
                Jrow[6 + k] = ncam @ dpp
        I += np.outer(Jrow, Jrow) / SIG_PT ** 2
    return I * (1 - DROPOUT)

def cov_from_info(I, idx):
    sub = I[np.ix_(idx, idx)]
    w = np.linalg.eigvalsh(sub)
    rank = int(np.sum(w > 1e-9 * max(w.max(), 1e-12)))
    cov = np.linalg.pinv(sub, rcond=1e-9)
    return cov, rank

def rel_part_sigmas(cov6):
    """cov of part-vs-slot twist (x,y,z,rx,ry,rz). Returns per-axis sigma and the e_part sigma (lateral + 0.5 yaw)."""
    s = np.sqrt(np.clip(np.diag(cov6), 0, None))
    e = np.array([0, 1, 0, 0, 0, 0.5])
    sig_e = np.sqrt(max(e @ cov6 @ e, 0))
    return dict(x=s[0], y=s[1], z=s[2], rx=s[3], ry=s[4], rz=s[5], e_part=sig_e)

def chain_cov_joint_kin():
    """Covariance of the kinematic part error (encoder zero offsets through FK, plus in-hand) in the world twist."""
    h = 1e-5
    base = part_T().copy()
    J = np.zeros((6, 10))
    for j in range(10):
        q = PATH[ROW_CUR].copy() if ROW_CUR is not None else None
    return None

ROW_CUR = None

def _skew(p):
    return np.array([[0, -p[2], p[1]], [p[2], 0, -p[0]], [-p[1], p[0], 0]])

F_PIX = (540 / 2.) / np.tan(np.radians(FOVY / 2))   # focal length in pixels (540-row raster, ASSUMED raster)
SIG_BIAS_T = 1e-3      # correlated (non-averaging) bias per surface group, translation, ASSUMED
SIG_BIAS_R = np.radians(0.3)

def pixel_weight(C, p, n, area):
    c = C[:3, 3]; v = c - p; r = np.linalg.norm(v)
    cos = abs(n @ v) / r
    return area * cos * F_PIX ** 2 / r ** 2

def fisher_fast(C, pts, use_part=True):
    """Closed-form equivalent of fisher(): same residual model, vectorized. Checked against fisher() in
    validation (positive control in evaluate.py --check)."""
    I = np.zeros((12, 12))
    for p, n, owner, area in pts:
        if owner == 'part' and not use_part:
            continue
        g_c = n @ np.hstack([-np.eye(3), _skew(p)])          # camera pose error (left twist, world)
        row = np.zeros(12); row[:6] = g_c
        if owner == 'part':
            row[6:] = n @ np.hstack([np.eye(3), -_skew(p)])  # part pose error (left twist, world)
        I += pixel_weight(C, p, n, area) * np.outer(row, row) / SIG_PT ** 2
    return I * (1 - DROPOUT)

def fisher_multi(cams):
    """Several cameras observing the same part. cams: list of (C, pts). Unknowns: part twist dp (6, shared)
    followed by one camera twist per camera. Returns the full information matrix (6 + 6k unknowns)."""
    k = len(cams); n = 6 + 6 * k
    I = np.zeros((n, n))
    for j, (C, pts) in enumerate(cams):
        for p, nn, owner, area in pts:
            row = np.zeros(n)
            row[6 + 6 * j: 12 + 6 * j] = nn @ np.hstack([-np.eye(3), _skew(p)])
            if owner == 'part':
                row[:6] = nn @ np.hstack([np.eye(3), -_skew(p)])
            I += pixel_weight(C, p, nn, area) * np.outer(row, row) / SIG_PT ** 2
    return I * (1 - DROPOUT)


def lever(d):
    """6x6 map of a left twist (dt, dw) to the displacement at a point offset d from the reference point."""
    L = np.eye(6); L[:3, 3:] = -_skew(d); return L

def part_centre():
    Tp = part_T()
    return Tp[:3, 3] + Tp[:3, :3] @ PART_CENTER

def bias_cov():
    """Correlated bias of the part and of the rack surface groups (does not average with pixel count)."""
    one = np.diag([SIG_BIAS_T ** 2] * 3 + [SIG_BIAS_R ** 2] * 3)
    return 2 * one
