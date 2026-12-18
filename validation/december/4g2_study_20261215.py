"""Amendment 4g2 feasibility study (dev, simulation only): palm-referenced check of the wrist-camera X.

Reference. In the scene the right_hand_palm_link mesh is a geom of right_wrist_yaw_link (no joint
between them), and the wrist camera is also on that body. The palm therefore has a constant pose H in
the wrist frame for every arm and finger posture. Finger joints move only the finger links.
Registration. Depth points are mapped to the wrist frame with the policy's X_hat (never the truth),
and the palm CAD is fitted with the in-hand ICP (inhand._icp) starting from H. The fit Q is the palm
pose in the wrist frame. With G = Q H^-1 we have G = X_hat X_true^-1, so G is the wrist-frame error of
X_hat, and the part-origin error is about t_G + r_G x p.
Statistic. beta = |t_G| + L |r_G| with L = 0.35 m (assumed envelope of the wrist-to-part lever). This
bounds the origin error for any lever up to L, so the acceptable value 2.0 mm applies to beta.

Evaluator-only quantities (X_true, G_true, beta_true) are used only for reporting, never for the test.
Usage (store and runtime env as in the study plan):  python -B validation/december/4g2_study_20261215.py
"""
import json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from trimstack.job import ROOT, STORE
from trimstack.inhand_study import build_wrist_root
from trimstack import inhand as ih
from trimstack import inhand_calibration as ic
from trimstack import handeye as he
from trimstack import handeye_sim as hs
from trimstack.vision import intrinsics

OCC_MM = 12.          # occluder band, as inhand.OCCLUDER_MM
PALM_BAND_MM = 15.
PALM_THR = [.005, .003, .002, .0015]   # ICP gate schedule; 10 mm early gates were pulled to a wrong minimum (partial palm view)
L_M = 0.35            # m, assumed lever envelope (verify against hold data)
ACCEPT_MM = 2.0       # acceptable shared bias (5 mm gate minus 2.78 mm exact-X worst, rounded down)
Z = 3.0               # one-sided z for the sampling term (provisional)
DEPTH_SIGMA = 0.0006  # m, engine.hold_noise
DROP = 0.05
CAL_DRAWS = list(range(8101, 8107))          # fresh natural draws (reduced for run time)
OFFSET_DRAWS = list(range(8131, 8133))       # draws with a systematic wrist encoder offset
OFFSET_RAD = np.radians(0.5)
N_FRAMES = 12
SEED = 20261215


def pose(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t; return T


def inv(T):
    return pose(T[:3, :3].T, -T[:3, :3].T @ T[:3, 3])


def rot_mm(R):
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec())))


def palm_cad(m, nsamp=40000):
    """Palm samples and outward normals in the palm mesh frame, and the palm geom pose H in the wrist frame."""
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
    if np.median(np.einsum('ij,ij->i', nhat, cen - V.mean(0))) < 0:   # orient outward
        nhat = -nhat
    rng = np.random.default_rng(7)
    pick = rng.choice(len(F), size=nsamp, p=area / area.sum())
    u = rng.random((nsamp, 2)); flip = u.sum(1) > 1; u[flip] = 1 - u[flip]
    a, b, c = tri[pick, 0], tri[pick, 1], tri[pick, 2]
    P = a + u[:, :1] * (b - a) + u[:, 1:] * (c - a)
    Nn = nhat[pick]
    Rg = Rotation.from_quat([m.geom_quat[g][1], m.geom_quat[g][2], m.geom_quat[g][3], m.geom_quat[g][0]]).as_matrix()
    H = pose(Rg, m.geom_pos[g].copy())
    return P, Nn, H, g


def fingers_and_arm(m):
    """Indices into the 43-vector: right arm hinges and right hand (finger) hinges, with ranges."""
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


class Scene:
    def __init__(self, vroot):
        self.m = mj.MjModel.from_xml_path(str(vroot / 'approach.xml'))
        self.d = mj.MjData(self.m)
        self.r = mj.Renderer(self.m, height=540, width=960, max_geom=8000)
        self.P, self.N, self.H, self.g = palm_cad(self.m)
        self.arm, self.fin, self.rng = fingers_and_arm(self.m)
        self.K = intrinsics((540, 960))
        self.vroot = vroot
        self.Hr0 = self.m.geom_pos[self.g].copy()

    def set_q(self, q):
        self.d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
        self.d.qpos[7:] = q
        mj.mj_forward(self.m, self.d)

    def X_true(self):
        b = self.d.body('right_wrist_yaw_link'); cam = self.d.cam('wrist_cam')
        Tw = pose(b.xmat.reshape(3, 3), b.xpos)
        Tc = pose(cam.xmat.reshape(3, 3) @ np.diag([1., -1., -1.]), cam.xpos)
        return inv(Tw) @ Tc

    def frame_points(self, q, rng, q_enc=None):
        """Camera-frame points from one noisy depth frame (engine hold_noise model, stride 2, estimator cuts).
        q is the true posture (rendered). q_enc is the encoder reading used for the occluder FK (default q + 0.2 mrad noise)."""
        self.set_q(q)
        self.r.update_scene(self.d, camera='wrist_cam')
        self.r.enable_depth_rendering()
        depth = self.r.render().copy()
        self.r.disable_depth_rendering()
        depth = depth + rng.normal(0, DEPTH_SIGMA, depth.shape).astype(np.float32)
        depth[rng.random(depth.shape) < DROP] = 0.
        h, w = depth.shape
        v, u = np.mgrid[0:h:2, 0:w:2].reshape(2, -1)
        z = depth[v, u].astype(float)
        ok = np.isfinite(z) & (z > .06) & (z < 2.5)
        v, u, z = v[ok], u[ok], z[ok]
        P = np.column_stack([(u - self.K[0, 2]) * z / self.K[0, 0], (v - self.K[1, 2]) * z / self.K[1, 1], z])
        if q_enc is None:
            q_enc = q + rng.normal(0, 2e-4, q.shape)
        self.set_q(q_enc)
        return P, self.other_links_wrist()

    def other_links_wrist(self):
        """Robot surface samples of every link except the palm, in the wrist frame, from FK (encoders only)."""
        gid, pts = ih._mesh_samples(str(self.vroot))
        keep = np.array([self.m.mesh(self.m.geom_dataid[g]).name != 'right_hand_palm_link' for g in gid])
        gid, pts = gid[keep], pts[keep]
        b = self.d.body('right_wrist_yaw_link')
        Tw = pose(b.xmat.reshape(3, 3), b.xpos)
        R = self.d.geom_xmat.reshape(-1, 3, 3)[gid]; t = self.d.geom_xpos[gid]
        Wd = np.einsum('nij,nj->ni', R, pts) + t
        return Wd @ inv(Tw)[:3, :3].T + inv(Tw)[:3, 3]

    def sample_q(self, rng, q0, arm_amp=.25, fingers='mixed', finger_offset=0.):
        q = q0.copy()
        q[self.arm] += rng.uniform(-arm_amp, arm_amp, len(self.arm))
        for k, i in enumerate(self.fin):
            if fingers == 'dock':
                continue
            lo, hi = self.rng[i]
            q[i] = rng.uniform(lo, hi) if rng.random() < .5 else q[i]
        q[self.fin] += finger_offset
        return q


def palm_fit(scene, frame, X):
    """Register the palm CAD in the wrist frame under X_hat. Returns G = Q H^-1 (the wrist-frame error of X_hat).
    frame = (camera-frame points, other-link samples in the wrist frame). Points within 12 mm of another link are dropped."""
    P_cam, occ = frame
    P = P_cam @ X[:3, :3].T + X[:3, 3]
    dO, _ = cKDTree(occ).query(P)
    P = P[dO > OCC_MM / 1000.]
    Vw = scene.P @ scene.H[:3, :3].T + scene.H[:3, 3]
    dd, _ = cKDTree(Vw).query(P, distance_upper_bound=PALM_BAND_MM / 1000.)
    P = P[np.isfinite(dd)]
    if len(P) < 200:
        return None
    tree = cKDTree(P)
    R, t = ih._icp(scene.P, scene.N, tree, P, scene.H[:3, :3].copy(), scene.H[:3, 3].copy(), X[:3, 3].copy(),
                   20, PALM_THR)
    Xs, Nw = ih._front(scene.P @ R.T + t, scene.N @ R.T, X[:3, 3])
    dist, k = cKDTree(Xs).query(P, distance_upper_bound=.003)
    inl = np.isfinite(dist)
    n_in, x_in = Nw[k[inl]], Xs[k[inl]]
    J = np.column_stack([n_in, np.cross(x_in, n_in)])   # lever about the wrist origin, the origin of G
    Phi = J.T @ J
    GR = R @ scene.H[:3, :3].T
    Gt = t - GR @ scene.H[:3, 3]
    G = pose(GR, Gt)
    return dict(G=G, inliers=int(inl.sum()), n=int(len(P)), Phi=Phi)


def beta(G):
    return float(np.linalg.norm(G[:3, 3]) + L_M * np.linalg.norm(Rotation.from_matrix(G[:3, :3]).as_rotvec()))


def check(scene, frames, X):
    """Frame-averaged palm statistic under X_hat. frames: list of camera-frame point arrays."""
    res = [palm_fit(scene, F, X) for F in frames]
    res = [r for r in res if r is not None]
    Gt = np.array([r['G'][:3, 3] for r in res])
    Gr = np.array([Rotation.from_matrix(r['G'][:3, :3]).as_rotvec() for r in res])
    mt, mr = Gt.mean(0), Gr.mean(0)
    # sampling covariance of the mean: per-frame information cov (depth sigma), divided by N
    covs = [DEPTH_SIGMA ** 2 * np.linalg.pinv(r['Phi'] + 1e-9 * np.eye(6)) for r in res]
    C = np.mean(covs, axis=0) / len(res)
    rng = np.random.default_rng(SEED)
    S = rng.multivariate_normal(np.r_[mt, mr], C, 2000, method='eigh')
    bs = np.linalg.norm(S[:, :3], axis=1) + L_M * np.linalg.norm(S[:, 3:], axis=1)
    mean_G = pose(Rotation.from_rotvec(mr).as_matrix(), mt)
    return dict(beta_hat_mm=1000 * beta(mean_G), sigma_beta_mm=1000 * float(bs.std()),
                beta_upper_mm=1000 * beta(mean_G) + Z * 1000 * float(bs.std()),
                per_axis_sigma_t_mm=(1000 * np.sqrt(np.diag(C)[:3])).tolist(),
                per_axis_sigma_r_deg=np.degrees(np.sqrt(np.diag(C)[3:])).tolist(),
                cond_info=float(np.linalg.cond(np.mean([r['Phi'] for r in res], axis=0))),
                inliers_median=float(np.median([r['inliers'] for r in res])), frames=len(res))


def truth(X_hat, X_true):
    G = X_hat @ inv(X_true)
    return 1000 * beta(G), G


def perturb(X, t_mm, rot_deg, rng):
    d = rng.normal(size=3); d /= np.linalg.norm(d)
    e = rng.normal(size=3); e /= np.linalg.norm(e)
    Dt = d * t_mm / 1000.
    Dr = Rotation.from_rotvec(e * np.radians(rot_deg)).as_matrix()
    return pose(Dr, Dt) @ X


def calibrate_offset(vroot, out, draw, offset):
    """The 4e procedure (handeye_sim.simulate_board, loo_qa) with a systematic reading error on the right-arm encoders."""
    q0 = np.asarray(ic.observe_qpos(vroot, 'S13'))[7:50]
    arm = fingers_and_arm(mj.MjModel.from_xml_path(str(vroot / 'approach.xml')))[0]
    off = np.zeros(43); off[arm] = offset
    for r in range(ic.MAX_ATTEMPTS):
        seed = draw + 1000 * r
        res = hs.simulate_board(vroot, q0, seed, he.TAG_SIZE_M, ic.SIGMA_PX, n_poses=ic.N_POSES, pert=ic.POSE_PERTURB,
                                enc_offset=off)
        if not res['ok']:
            continue
        qa = he.loo_qa(res['W'], res['C'])
        if qa['passed']:
            return dict(X=res['X'], attempt=r, qa=qa, draw=draw, offset_rad=float(offset))
    return None


def main():
    out = Path(STORE) / 'g2study'
    out.mkdir(parents=True, exist_ok=True)
    vroot = build_wrist_root(out / 'wrist_root')
    scene = Scene(vroot)
    q0 = np.asarray(ic.observe_qpos(vroot, 'S13'))[7:50]
    scene.set_q(q0)
    X_true = scene.X_true()
    rng = np.random.default_rng(SEED)
    result = dict(schema='4g2_feasibility/1', dev_only=True, simulation_only=True,
                  acceptable_mm=ACCEPT_MM, L_m=L_M, z=Z, draws_natural=CAL_DRAWS, draws_offset=OFFSET_DRAWS)
    # Visibility and palm rigidity at X_true, several postures.
    frames = [scene.frame_points(scene.sample_q(rng, q0, arm_amp=.6 if i % 2 else .25,
                                                fingers='mixed' if i % 3 else 'dock'), rng) for i in range(N_FRAMES)]
    b0, G0 = truth(X_true, X_true)
    result['registration_bias_at_X_true'] = dict(beta_true_mm=b0, **check(scene, frames, X_true))
    # Natural draws: calibrate through the policy pipeline (produce), then check.
    cal_rows = []
    for dr in CAL_DRAWS:
        cdir = out / f'cal_{dr}'
        ic.produce(cdir, dr)
        X = ic.load_calibration(cdir / 'calibration.json')['X']
        bt, _ = truth(X, X_true)
        st = check(scene, frames, X)
        cal_rows.append(dict(draw=dr, kind='natural', beta_true_mm=bt, **st))
        print('draw', dr, 'beta_true', round(bt, 3), 'beta_hat', round(st['beta_hat_mm'], 3), flush=True)
    for dr in OFFSET_DRAWS:
        c = calibrate_offset(vroot, out, dr, OFFSET_RAD)
        if c is None:
            cal_rows.append(dict(draw=dr, kind='offset', failed=True)); continue
        bt, _ = truth(c['X'], X_true)
        st = check(scene, frames, c['X'])
        cal_rows.append(dict(draw=dr, kind='offset', offset_deg=0.5, beta_true_mm=bt, **st))
        print('offset draw', dr, 'beta_true', round(bt, 3), 'beta_hat', round(st['beta_hat_mm'], 3), flush=True)
    result['calibrations'] = cal_rows
    # Perturbation sweep on X_hat of the first natural draw (perturbs X_hat itself, not the residual).
    X0 = ic.load_calibration(out / f'cal_{CAL_DRAWS[0]}' / 'calibration.json')['X']
    sweep = []
    for mag in [0., 1., 2., 3.]:
        for k in range(12):
            Xp = perturb(X0, mag, .3, rng)
            bt, _ = truth(Xp, X_true)
            st = check(scene, frames[:6], Xp)
            sweep.append(dict(t_mm=mag, rot_deg=.3, beta_true_mm=bt, beta_hat_mm=st['beta_hat_mm'],
                              sigma_beta_mm=st['sigma_beta_mm']))
    result['perturbation_sweep'] = sweep
    # Reference side. (a) finger encoder offset of 0.5 deg in the rendered scene, (b) palm mount error 0.5 mm + 0.1 deg
    # (rigid edit of the palm geom in a copied scene is not needed: the render model is edited in place and restored).
    fr_fo = []
    for _ in range(6):
        qt = scene.sample_q(rng, q0, fingers='mixed')
        qe_ = qt.copy(); qe_[scene.fin] += np.radians(.5)   # encoder reading of the fingers is offset; truth unchanged
        fr_fo.append(scene.frame_points(qt, rng, q_enc=qe_))
    result['ref_finger_encoder_offset'] = dict(baseline=check(scene, frames[:6], X0)['beta_hat_mm'],
                                               with_offset=check(scene, fr_fo, X0)['beta_hat_mm'])
    base_pos, base_quat = scene.m.geom_pos[scene.g].copy(), scene.m.geom_quat[scene.g].copy()
    eps_t = np.array([.0005, 0, 0])
    eps_R = Rotation.from_rotvec([0, 0, np.radians(.1)]).as_matrix()
    scene.m.geom_pos[scene.g] = eps_t + eps_R @ base_pos        # mount error applied on the wrist side
    qe = np.zeros(4); mj.mju_mat2Quat(qe, (eps_R @ Rotation.from_quat([base_quat[1], base_quat[2], base_quat[3], base_quat[0]]).as_matrix()).ravel())
    scene.m.geom_quat[scene.g] = qe
    fr_pal = [scene.frame_points(scene.sample_q(rng, q0), rng) for _ in range(6)]
    bt_eps = 1000 * beta(pose(eps_R, eps_t))
    scene.m.geom_pos[scene.g] = base_pos; scene.m.geom_quat[scene.g] = base_quat
    result['ref_palm_mount_error'] = dict(eps_t_mm=.5, eps_rot_deg=.1, beta_of_eps_mm=bt_eps,
                                          beta_hat_mm=check(scene, fr_pal, X0)['beta_hat_mm'],
                                          baseline_beta_hat_mm=check(scene, frames[:6], X0)['beta_hat_mm'])
    (Path(__file__).parent / '4g2_feasibility_20261215.json').write_text(json.dumps(result, indent=1, default=float) + '\n')
    print('wrote json')


if __name__ == '__main__':
    main()
