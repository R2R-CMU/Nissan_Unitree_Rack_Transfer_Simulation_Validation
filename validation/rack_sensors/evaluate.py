"""Per-route-row covariance of part relative to slot, all terms expressed at the part centre.
Conventions: a left twist about the world origin (Fisher and Jacobians) is moved to the part centre c with
lever(c); a term given at a point P (camera, pelvis, part centre) with its own displacement is moved with
lever(c - P). All magnitudes not measured in this repository are ASSUMED (geom.py SIG_* and the constants below).
Writes JSON to argv[1]; optional argv[2] rows, argv[3] bracket json {"pos","aim"}."""
import json, sys
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import geom as G

SIG_TAG_T, SIG_TAG_R = 2e-3, np.radians(0.5)     # head-to-rack camera pose from rack tags, ASSUMED
SIG_CAL_T, SIG_CAL_R = 1e-3, np.radians(0.2)     # bracket camera-to-rack mount calibration, ASSUMED

def twist_of(T):
    return np.r_[T[:3, 3], Rot.from_matrix(T[:3, :3]).as_rotvec()]

def joint_jacobians(row):
    q0 = G.PATH[row].copy(); h = 1e-5
    G.set_state(row=row); P0 = G.part_T(); C0 = {k: G.camera_pose(k) for k in ['head', 'wrist']}
    Jp = np.zeros((6, 9)); Jc = {k: np.zeros((6, 9)) for k in C0}
    for j in range(9):
        q = q0.copy(); q[j] += h
        G.set_state(joints=q)
        Jp[:, j] = twist_of(G.part_T() @ G.inv(P0)) / h
        for k in C0:
            Jc[k][:, j] = twist_of(G.camera_pose(k) @ G.inv(C0[k])) / h
    G.set_state(row=row)
    return Jp, Jc

def diag6(st, sr):
    return np.diag([st ** 2] * 3 + [sr ** 2] * 3)

def to_centre(cov_o, c):
    L = G.lever(c); return L @ cov_o @ L.T

def at_point(sig_diag, P, c):
    L = G.lever(c - P); return L @ sig_diag @ L.T

def sigmas_centre(cov_c):
    return G.rel_part_sigmas(cov_c)

def direct(C):
    pts = G.sample_points(C)
    I = G.fisher_fast(C, pts)
    if np.linalg.matrix_rank(I, tol=1e-9 * np.abs(I).max()) < 12:
        return None, 'rank<12', pts
    cov_o = np.linalg.inv(I)[6:12, 6:12]
    return cov_o, 'ok', pts

def calibrated(C):
    pts = G.sample_points(C)
    I = G.fisher_fast(C, pts)
    Ipp = I[6:12, 6:12]
    if np.linalg.matrix_rank(Ipp, tol=1e-9 * np.abs(Ipp).max()) < 6:
        return None, 'rank<6', pts
    return np.linalg.inv(Ipp), 'ok', pts

def chain(kind, C, pts_rack, Jp, Jc, c, cam_ext, base_pel, use_rack_faces=True):
    """Part from kinematics, slot from camera. Returns centre-frame covariance and the camera-rack rank."""
    S_enc = np.diag([G.SIG_ENC ** 2] * 9)
    if use_rack_faces:
        I = G.fisher_fast(C, pts_rack, use_part=False)
        if np.linalg.matrix_rank(I[:6, :6], tol=1e-9 * max(np.abs(I[:6, :6]).max(), 1e-12)) < 6:
            return None, 'camera rack rank<6'
        cov_cam = to_centre(np.linalg.inv(I[:6, :6]), c)
    else:
        cov_cam = np.zeros((6, 6))
    Jrel = Jp - (Jc[kind] if kind in Jc else 0)
    cov = cov_cam + to_centre(Jrel @ S_enc @ Jrel.T, c)
    cov += at_point(diag6(*cam_ext), C[:3, 3], c)                   # camera mount / tag / calibration at camera
    cov += at_point(diag6(G.SIG_INH_T, G.SIG_INH_R), c, c)          # in-hand at part centre
    if base_pel is not None:
        cov += at_point(diag6(G.SIG_BASE_T, G.SIG_BASE_R), base_pel, c)
    return cov, 'ok'

def run_row(row, bpos, baim, Jp, Jc):
    G.set_state(row=row)
    c = G.part_centre(); pel = G.D.xpos[G.M.body('pelvis').id].copy()
    out = {'centre': c.round(4).tolist()}
    Ch = G.camera_pose('head'); Cw = G.camera_pose('wrist'); Cb = G.camera_pose('bracket', bpos, baim)
    bias = G.bias_cov()

    def store(name, cov, status, extra=None):
        if cov is None:
            out[name] = dict(status=status, sig=None)
        else:
            s = sigmas_centre(cov + bias if 'direct' in name or 'cal' in name else cov)
            out[name] = dict(status=status, sig=s)
        if extra: out[name].update(extra)

    cov, st, pts = direct(Ch)
    store('head_direct', None if cov is None else to_centre(cov, c), st,
          dict(part_samples=sum(p[2] == 'part' for p in pts)))
    rh = [p for p in pts if p[2] == 'rack']
    cov, st = chain('head', Ch, rh, Jp, Jc, c, (G.SIG_HEAD_T, G.SIG_HEAD_R), None)
    store('head_chain', cov, st, dict(rack_samples=len(rh)))

    cov, st, pts = direct(Cw)
    store('wrist_direct', None if cov is None else to_centre(cov, c), st,
          dict(part_samples=sum(p[2] == 'part' for p in pts)))
    rw = [p for p in pts if p[2] == 'rack']
    cov, st = chain('wrist', Cw, rw, Jp, Jc, c, (G.SIG_HEAD_T, G.SIG_HEAD_R), None)
    store('wrist_chain', cov, st, dict(rack_samples=len(rw)))

    cov, st, pts = direct(Cb)
    store('bracket_direct', None if cov is None else to_centre(cov, c), st,
          dict(part_samples=sum(p[2] == 'part' for p in pts), rack_samples=sum(p[2] == 'rack' for p in pts)))
    cov, st, pts = calibrated(Cb)
    if cov is None:
        out['bracket_cal'] = dict(status=st, sig=None)
    else:
        tot = to_centre(cov, c) + at_point(diag6(SIG_CAL_T, SIG_CAL_R), Cb[:3, 3], c) + bias
        out['bracket_cal'] = dict(status=st, sig=sigmas_centre(tot))
    rb = [p for p in pts if p[2] == 'rack']
    cov, st = chain('bracket', Cb, rb, Jp, {}, c, (G.SIG_BRK_T, G.SIG_BRK_R), pel)
    store('bracket_chain', cov, st, dict(rack_samples=len(rb)))
    # bracket_direct needs bias added explicitly (store() adds bias for direct/cal names)
    return out

if __name__ == '__main__':
    rows = [int(x) for x in sys.argv[2].split(',')] if len(sys.argv) > 2 and sys.argv[2] else list(range(len(G.PATH)))
    bpos, baim = [-0.30, -0.25, 1.55], [0.25, -0.60, 1.12]
    if len(sys.argv) > 3:
        bp = json.loads(sys.argv[3]); bpos, baim = bp['pos'], bp['aim']
    res = {}
    for r in rows:
        Jp, Jc = joint_jacobians(r)
        res[r] = run_row(r, bpos, baim, Jp, Jc)
    json.dump(dict(rows=res, bracket=dict(pos=bpos, aim=baim)), open(sys.argv[1], 'w'), indent=0, default=float)
    print('rows', len(res))
