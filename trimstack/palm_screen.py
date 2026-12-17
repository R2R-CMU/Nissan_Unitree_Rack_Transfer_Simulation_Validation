"""Calibration-time palm gross-bias screen for the wrist-camera calibration X_hat (Amendment 9, check 3; dev, sim only).

Ported from the Amendment 4g2b dev script (validation/december/4g2b_palm_bias_20261216.py, variant v2, which
reuses 4g2_study_20261215.py for the scene, CAD and constants). The numerics are the dev code, unchanged:
  - the right_hand_palm_link mesh is rigid on right_wrist_yaw_link, so its pose H in the wrist frame is fixed;
  - each frame: one rendered wrist depth frame (engine hold noise 0.6 mm, 5 % dropout, stride 2), depth-grid normals,
    points mapped to the wrist frame with X_hat, other robot links (encoder FK, 0.2 mrad encoder noise) masked
    within 12 mm, palm band 15 mm around H;
  - v2 registration: data-to-model point-to-plane ICP from H, gates 5/3/2/1.5 mm, 30 degree normal gate;
    a frame with fewer than 1500 surviving matches is refused;
  - G = Q H^-1 per frame as the 6-vector (t_mm, L*rotvec_mm), L = 0.35 m; the frame vectors are averaged over the
    accepted frames and beta_hat = ||mean t|| + ||mean L*rotvec|| (the dev check() statistic).
  - postures: S13 dock q0, arm amplitude alternating 0.25 / 0.6 rad, fingers in the dock posture on every third frame.
    The RNG stream default_rng(frame_seed) is consumed in the dev order: posture, depth noise, dropout, encoder noise.

POLICY / TRUTH SEPARATION (the point of this module):
  screen()  uses ONLY policy-visible inputs: the rendered wrist depth (the simulated sensor), the commanded posture
            and its encoder reading (with the dev encoder noise model), the palm and robot CAD of the wrist model, and
            X_hat / cov from the policy-visible calibration.json (validated by inhand_calibration.load_calibration).
            It never opens calibration_eval.json, never reads the camera pose of the simulator (X_true), never renders
            segmentation and never computes beta against truth. The simulator (_World) only renders depth; the
            policy-side model (_Robot) is a separate MjModel/MjData used for CAD and encoder FK, and its camera pose
            is never read.
  screen_truth_report()  is evaluator-only. It reads X_true from the simulator, calibration_eval.json and
            (optionally) segmentation labels, and writes palm_screen_eval.json. It is never called inside screen()
            and its output must never feed an accept/reject decision.

Usage (dev): python -m trimstack.palm_screen CAL_DIR FRAME_SEED [--threshold-mm T] [--out RESULT.json]
       evaluator only, afterwards: python -m trimstack.palm_screen CAL_DIR FRAME_SEED --truth-from RESULT.json [--labels]
"""
import argparse, json
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .job import sha
from . import inhand as ih
from . import inhand_calibration as ic
from .vision import intrinsics

SCHEMA = 'palm_screen/1'
STATISTIC = '4g2b v2: d2m point-to-plane, 30 deg normal gate, refuse frame < 1500 matches, beta=||mean t||+||mean L*rotvec||, L=0.35 m'
# Constants of 4g2_study_20261215.py and 4g2b_palm_bias_20261216.py (unchanged).
OCC_MM = 12.
PALM_BAND_MM = 15.
PALM_THR = [.005, .003, .002, .0015]
L_M = 0.35
DEPTH_SIGMA = 0.0006
DROP = 0.05
ENC_SIGMA = 2e-4
N_FRAMES = 12
MIN_MATCH = 1500
NORMAL_DEG = 30.
EVAL_FILE = 'palm_screen_eval.json'


def pose(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t; return T


def inv(T):
    return pose(T[:3, :3].T, -T[:3, :3].T @ T[:3, 3])


def vec6(G):
    return np.r_[1000 * G[:3, 3], 1000 * L_M * Rotation.from_matrix(G[:3, :3]).as_rotvec()]


def beta_mm(G):
    return float(1000 * (np.linalg.norm(G[:3, 3]) + L_M * np.linalg.norm(Rotation.from_matrix(G[:3, :3]).as_rotvec())))


def palm_cad(m, nsamp=40000):
    """Palm samples and outward normals in the palm mesh frame, and the palm geom pose H in the wrist frame (4g2)."""
    bw = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'right_wrist_yaw_link')
    g = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bw and m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH
         and m.mesh(m.geom_dataid[g]).name == 'right_hand_palm_link'][0]
    mid = m.geom_dataid[g]
    va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
    V = m.mesh_vert[va:va + vn].astype(float)
    F = m.mesh_face[fa:fa + fn]
    tri = V[F]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = .5 * np.linalg.norm(nrm, axis=1)
    nhat = nrm / np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    cen = tri.mean(axis=1)
    if np.median(np.einsum('ij,ij->i', nhat, cen - V.mean(0))) < 0:
        nhat = -nhat
    rng = np.random.default_rng(7)
    pick = rng.choice(len(F), size=nsamp, p=area / area.sum())
    u = rng.random((nsamp, 2)); flip = u.sum(1) > 1; u[flip] = 1 - u[flip]
    a, b, c = tri[pick, 0], tri[pick, 1], tri[pick, 2]
    P = a + u[:, :1] * (b - a) + u[:, 1:] * (c - a)
    Rg = Rotation.from_quat([m.geom_quat[g][1], m.geom_quat[g][2], m.geom_quat[g][3], m.geom_quat[g][0]]).as_matrix()
    return P, nhat[pick], pose(Rg, m.geom_pos[g].copy()), g


def fingers_and_arm(m):
    """Indices into the 43-vector: right arm hinges and right hand hinges, with ranges (4g2)."""
    arm, fin, rng_ = [], [], {}
    for j in range(m.njnt):
        nm = m.joint(j).name
        if not nm.startswith('right_') or m.jnt_type[j] != 3:
            continue
        i = m.jnt_qposadr[j] - 7
        if 'hand' in nm:
            fin.append(i)
        elif any(k in nm for k in ('shoulder', 'elbow', 'wrist')):
            arm.append(i)
        else:
            continue
        rng_[i] = m.jnt_range[j] if m.jnt_limited[j] else np.array([-1., 1.])
    return np.array(sorted(arm)), np.array(sorted(fin)), rng_


def _set_q(m, d, q):
    d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
    d.qpos[7:] = q
    mj.mj_forward(m, d)


class _World:
    """The simulator: renders the wrist depth image at the true posture. Its camera pose is truth; only the
    rendered image leaves this class in screen()."""

    def __init__(self, vroot):
        self.m = mj.MjModel.from_xml_path(str(vroot / 'approach.xml'))
        self.d = mj.MjData(self.m)
        self.r = mj.Renderer(self.m, height=540, width=960, max_geom=8000)

    def depth(self, q):
        _set_q(self.m, self.d, q)
        self.r.update_scene(self.d, camera='wrist_cam')
        self.r.enable_depth_rendering(); depth = self.r.render().copy(); self.r.disable_depth_rendering()
        return depth

    def segmentation(self, q):
        """Evaluator only (screen_truth_report)."""
        _set_q(self.m, self.d, q)
        self.r.update_scene(self.d, camera='wrist_cam')
        self.r.enable_segmentation_rendering(); seg = self.r.render()[..., 0].copy(); self.r.disable_segmentation_rendering()
        return seg

    def X_true(self, q):
        """Evaluator only (screen_truth_report): wrist-to-camera transform of the simulated camera."""
        _set_q(self.m, self.d, q)
        b = self.d.body('right_wrist_yaw_link'); cam = self.d.cam('wrist_cam')
        Tw = pose(b.xmat.reshape(3, 3), b.xpos)
        Tc = pose(cam.xmat.reshape(3, 3) @ np.diag([1., -1., -1.]), cam.xpos)
        return inv(Tw) @ Tc

    def close(self):
        self.r.close()


class _Robot:
    """Policy-side robot model: palm CAD, H, joint layout and encoder FK of the other links. Separate MjModel/MjData
    from the world; its camera pose is never read."""

    def __init__(self, vroot):
        self.vroot = vroot
        self.m = mj.MjModel.from_xml_path(str(vroot / 'approach.xml'))
        self.d = mj.MjData(self.m)
        self.P, self.N, self.H, self.g = palm_cad(self.m)
        self.arm, self.fin, self.rng = fingers_and_arm(self.m)

    def other_links_wrist(self, q_enc):
        """Robot surface samples of every link except the palm, in the wrist frame, from encoder FK (4g2)."""
        _set_q(self.m, self.d, q_enc)
        gid, pts = ih._mesh_samples(str(self.vroot))
        keep = np.array([self.m.mesh(self.m.geom_dataid[g]).name != 'right_hand_palm_link' for g in gid])
        gid, pts = gid[keep], pts[keep]
        b = self.d.body('right_wrist_yaw_link')
        Tw = pose(b.xmat.reshape(3, 3), b.xpos)
        R = self.d.geom_xmat.reshape(-1, 3, 3)[gid]; t = self.d.geom_xpos[gid]
        Wd = np.einsum('nij,nj->ni', R, pts) + t
        return Wd @ inv(Tw)[:3, :3].T + inv(Tw)[:3, 3]

    def sample_q(self, rng, q0, arm_amp=.25, fingers='mixed'):
        q = q0.copy()
        q[self.arm] += rng.uniform(-arm_amp, arm_amp, len(self.arm))
        for i in self.fin:
            if fingers == 'dock':
                continue
            lo, hi = self.rng[i]
            q[i] = rng.uniform(lo, hi) if rng.random() < .5 else q[i]
        return q


def _posture(robot, q0, rng, i):
    """Same posture mix as 4g2b sample_posture."""
    return robot.sample_q(rng, q0, arm_amp=.6 if i % 2 else .25, fingers='dock' if i % 3 == 0 else 'mixed')


def _frame(world, robot, q, rng, stride=2):
    """One policy-visible frame (4g2b frames() without the segmentation label): camera-frame points, depth-grid
    normals (facing the camera) and the other-link samples from encoder FK. RNG order: noise, dropout, encoder."""
    depth = world.depth(q)
    depth = depth + rng.normal(0, DEPTH_SIGMA, depth.shape).astype(np.float32)
    depth[rng.random(depth.shape) < DROP] = 0.
    h, w = depth.shape
    vg, ug = np.mgrid[0:h:stride, 0:w:stride]
    D = depth[vg, ug].astype(float)
    valid = np.isfinite(D) & (D > .06) & (D < 2.5)
    K = intrinsics((540, 960))
    Dv = np.where(valid, D, np.nan)
    Pg = np.dstack([(ug - K[0, 2]) * Dv / K[0, 0], (vg - K[1, 2]) * Dv / K[1, 1], Dv])
    dU = np.full_like(Pg, np.nan); dV = np.full_like(Pg, np.nan)
    dU[:, 1:-1] = Pg[:, 2:] - Pg[:, :-2]
    dV[1:-1, :] = Pg[2:, :] - Pg[:-2, :]
    with np.errstate(invalid='ignore', divide='ignore'):
        Ng = np.cross(dU, dV); Ng = Ng / np.linalg.norm(Ng, axis=2, keepdims=True)
        sg = np.sign(np.einsum('ijk,ijk->ij', Ng, Pg))
        Ng = Ng * (-sg)[..., None]
    q_enc = q + rng.normal(0, ENC_SIGMA, q.shape)
    return Pg[valid], robot.other_links_wrist(q_enc), Ng[valid], (vg, ug, valid)


def _icp_d2m(robot, Pk, Nk, c, iters, thr, normal_deg):
    """Data-to-model point-to-plane ICP from H (4g2b icp_d2m)."""
    R, t = robot.H[:3, :3].copy(), robot.H[:3, 3].copy()
    nmatch = 0
    for it in range(iters):
        th = thr[min(it, len(thr) - 1)]
        Xc = robot.P @ R.T + t; Nw = robot.N @ R.T
        Xc, Nw = ih._front(Xc, Nw, c)
        if len(Xc) < 20:
            break
        dist, j = cKDTree(Xc).query(Pk, distance_upper_bound=th)
        ok = np.isfinite(dist)
        cosang = np.einsum('ij,ij->i', np.nan_to_num(Nk[ok]), Nw[j[ok]])
        sel = np.where(ok)[0][cosang > np.cos(np.radians(normal_deg))]
        if len(sel) < 20:
            break
        nmatch = len(sel)
        n = Nw[j[sel]]; Xk = Xc[j[sel]]; P_ = Pk[sel]
        r = np.einsum('ij,ij->i', n, P_ - Xk)
        J = np.column_stack([n, np.cross(Xk - t, n)])
        delta = np.linalg.solve(J.T @ J + np.diag([1e-6] * 3 + [1e-5] * 3), J.T @ r)
        t = t + delta[:3]
        R = Rotation.from_rotvec(np.clip(delta[3:], -.05, .05)).as_matrix() @ R
    return R, t, nmatch


def _palm_G(robot, P_cam, occ, normals, X):
    """Palm registration under X_hat (4g2b palm_G, v2). Returns G, match count and the kept point indices."""
    P = P_cam @ X[:3, :3].T + X[:3, 3]
    dO, _ = cKDTree(occ).query(P)
    keep = dO > OCC_MM / 1000.
    Vw = robot.P @ robot.H[:3, :3].T + robot.H[:3, 3]
    dd, _ = cKDTree(Vw).query(P, distance_upper_bound=PALM_BAND_MM / 1000.)
    keep &= np.isfinite(dd)
    idx = np.where(keep)[0]
    Nk = normals[idx] @ X[:3, :3].T
    R, t, nmatch = _icp_d2m(robot, P[idx], Nk, X[:3, 3], 20, PALM_THR, NORMAL_DEG)
    GR = R @ robot.H[:3, :3].T
    return pose(GR, t - GR @ robot.H[:3, 3]), nmatch, idx


def _load(cal_dir):
    """Policy-visible inputs only: calibration.json (validated) and the wrist model it names."""
    cal_dir = Path(cal_dir)
    cal = ic.load_calibration(cal_dir / 'calibration.json')
    vroot = cal_dir / 'wrist_root'
    if sha(vroot / 'approach.xml') != cal['record']['wrist_approach_sha']:
        raise ValueError('calibration.json is for another wrist model')
    q0 = np.asarray(ic.observe_qpos(vroot, 'S13'))[7:50]
    return cal, vroot, q0


def screen(cal_dir, frame_seed, n_frames=N_FRAMES):
    """Palm gross-bias screen of the calibration in cal_dir. POLICY INPUTS ONLY (see module docstring).

    Returns dict(beta_hat_mm, n_accepted, n_frames, frames=[...], mean_vec_mm, policy_inputs_only=True, ...).
    beta_hat_mm is NaN when no frame is accepted; use decide() for the fail-closed accept rule."""
    cal, vroot, q0 = _load(cal_dir)
    X = cal['X']
    world, robot = _World(vroot), _Robot(vroot)
    rng = np.random.default_rng(frame_seed)
    rows = []
    try:
        for i in range(n_frames):
            q = _posture(robot, q0, rng, i)
            P, occ, nrm, _ = _frame(world, robot, q, rng)
            G, nm, _ = _palm_G(robot, P, occ, nrm, X)
            rows.append(dict(i=i, v_mm=vec6(G).tolist(), nmatch=int(nm), accepted=bool(nm >= MIN_MATCH)))
    finally:
        world.close()
    acc = np.array([r['v_mm'] for r in rows if r['accepted']]).reshape(-1, 6)
    if len(acc):
        m = acc.mean(0)
        b = float(np.linalg.norm(m[:3]) + np.linalg.norm(m[3:]))
        bs = np.random.default_rng(frame_seed + 1).integers(0, len(acc), size=(2000, len(acc)))
        bm = acc[bs].mean(1)
        bsd = float(np.std(np.linalg.norm(bm[:, :3], axis=1) + np.linalg.norm(bm[:, 3:], axis=1)))
    else:
        m, b, bsd = np.full(6, np.nan), float('nan'), float('nan')
    return dict(schema=SCHEMA, statistic=STATISTIC, policy_inputs_only=True,
                inputs=['wrist depth (rendered, 0.6 mm noise, 5% dropout)', 'commanded posture + encoder reading (0.2 mrad noise)',
                        'palm and robot CAD of the wrist model', 'X_hat from calibration.json'],
                calibration_sha=sha(Path(cal_dir) / 'calibration.json'), frame_seed=int(frame_seed), n_frames=len(rows),
                n_accepted=int(len(acc)), beta_hat_mm=b, beta_boot_sd_mm=bsd,
                mean_vec_mm=[None if not np.isfinite(x) else float(x) for x in m], frames=rows)


def decide(result, threshold_mm):
    """Fail-closed accept rule: accept only if at least one frame is accepted, beta_hat is finite and <= T."""
    b = result['beta_hat_mm']
    ok = result['n_accepted'] > 0 and b is not None and np.isfinite(b) and b <= threshold_mm
    reason = ('no accepted frame' if result['n_accepted'] == 0 else 'non-finite beta_hat' if not np.isfinite(b)
              else f'beta_hat {b:.3f} mm > T {threshold_mm} mm' if b > threshold_mm else 'pass')
    return dict(accept=bool(ok), threshold_mm=float(threshold_mm), reason=reason)


def screen_truth_report(cal_dir, result, out=None, labels=False):
    """EVALUATOR ONLY. Never called by screen() and never used for the accept/reject decision.

    Reads X_true from the simulator, the calibration's evaluator file (calibration_eval.json) and, with labels=True,
    replays the same frame stream to count palm segmentation labels among the kept points. Writes
    palm_screen_eval.json (or out) and returns the record."""
    cal_dir = Path(cal_dir)
    cal, vroot, q0 = _load(cal_dir)
    world = _World(vroot)
    try:
        X_true = world.X_true(q0)
        G_true = cal['X'] @ inv(X_true)
        rec = dict(scope='Evaluator only. Truth of the palm screen. Not read by the policy or the screen decision.',
                   calibration_sha=sha(cal_dir / 'calibration.json'), frame_seed=result['frame_seed'],
                   beta_true_mm=beta_mm(G_true), vec_true_mm=vec6(G_true).tolist(),
                   beta_hat_mm=result['beta_hat_mm'] if result['beta_hat_mm'] is not None and np.isfinite(result['beta_hat_mm']) else None,
                   n_accepted=result['n_accepted'])
        ev = cal_dir / 'calibration_eval.json'
        if ev.exists():
            e = json.loads(ev.read_text())
            rec['calibration_eval'] = {k: e.get(k) for k in ('draw', 'final_seed', 'err_t_mm', 'err_r_deg', 'verdict')}
        if labels:
            robot = _Robot(vroot)
            rng = np.random.default_rng(result['frame_seed'])
            purity = []
            for i in range(result['n_frames']):
                q = _posture(robot, q0, rng, i)
                P, occ, nrm, (vg, ug, valid) = _frame(world, robot, q, rng)
                _, nm, idx = _palm_G(robot, P, occ, nrm, cal['X'])
                lab = world.segmentation(q)[vg, ug][valid] == robot.g
                purity.append(dict(i=i, nmatch=int(nm), kept=int(len(idx)),
                                   palm_label_fraction=float(lab[idx].mean()) if len(idx) else None))
            rec['frames_palm_label'] = purity
    finally:
        world.close()
    out = Path(out) if out else cal_dir / EVAL_FILE
    out.write_text(json.dumps(rec, indent=1, allow_nan=False, default=float) + '\n')
    return rec


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('cal_dir'); ap.add_argument('frame_seed', type=int)
    ap.add_argument('--n-frames', type=int, default=N_FRAMES)
    ap.add_argument('--threshold-mm', type=float, default=None)
    ap.add_argument('--out', default=None, help='write the policy-side result JSON here (new file)')
    ap.add_argument('--truth-from', default=None,
                    help='EVALUATOR ONLY: skip the screen; write the truth report for this saved screen result')
    ap.add_argument('--labels', action='store_true', help='with --truth-from: also count palm segmentation labels')
    a = ap.parse_args()
    if a.truth_from:
        res = json.loads(Path(a.truth_from).read_text())
        if res['frame_seed'] != a.frame_seed or res['calibration_sha'] != sha(Path(a.cal_dir) / 'calibration.json'):
            raise SystemExit('screen result does not belong to this calibration / frame seed')
        t = screen_truth_report(a.cal_dir, res, labels=a.labels)
        print(json.dumps(dict(beta_true_mm=t['beta_true_mm'])), flush=True)
        raise SystemExit(0)
    res = screen(a.cal_dir, a.frame_seed, a.n_frames)
    if a.threshold_mm is not None:
        res['decision'] = decide(res, a.threshold_mm)
    if a.out:
        with open(a.out, 'x') as f:
            f.write(json.dumps(res, indent=1, default=float) + '\n')
    print(json.dumps({k: res[k] for k in ('beta_hat_mm', 'n_accepted', 'n_frames')} | ({'decision': res['decision']} if 'decision' in res else {}), default=float), flush=True)
