"""Step 2 (small): bracket depth camera at (-0.3,-0.25,1.55) aimed at (0.25,-0.60,1.12). Rows 25, 50, 77;
10 draws; stereo depth noise with dropout and edge pixels; mount error after calibration (none, 2 mm/0.2 deg,
5 mm/0.5 deg); start 15 mm / 5 deg. Rules in RENDER_NOTES.md. Writes JSON to argv[1]. Visibility is in visibility.py.
Stereo noise model is the one of inhand_raised_study.py (commit 919c08961), adapted to f = F_PX and baseline 0.07 m."""
import json, sys, time
import numpy as np
import geom as G
import rack_fit as R
from scipy.spatial.transform import Rotation as Rot

FL = R.F_PX
BASE_M, DISP_PX, FLOOR_M, DROP, EDGE_M = 0.07, 0.08, 0.0006, 0.05, 0.02

def stereo_noise(depth, rng):
    z = depth.astype(np.float64)
    sig = np.sqrt(FLOOR_M ** 2 + (z ** 2 * DISP_PX / (FL * BASE_M)) ** 2)
    out = z + rng.normal(0., 1., z.shape) * sig
    edge = np.zeros(z.shape, bool)
    sh = ((0, 1), (1, 0), (0, -1), (-1, 0))
    for dv, du in sh:
        edge |= np.abs(z - np.roll(z, (dv, du), axis=(0, 1))) > EDGE_M
    dil = edge.copy()
    for dv, du in sh:
        dil |= np.roll(edge, (dv, du), axis=(0, 1))
    out[dil] = 0.
    out[rng.random(z.shape) < DROP] = 0.
    out[out < 0.] = 0.
    return out

def true_T():
    T = np.eye(4); T[:3, :3] = G.D.xmat[G.PART_BODY].reshape(3, 3); T[:3, 3] = G.D.xpos[G.PART_BODY]; return T

def mount_err(rng, sig_t_mm, sig_r_deg, C):
    """Camera pose error with the rotation pivot at the camera centre (not the world origin)."""
    d = np.zeros(6)
    d[:3] = rng.normal(size=3) * sig_t_mm * 1e-3
    d[3:] = rng.normal(size=3) * np.radians(sig_r_deg)
    p = C[:3, 3]
    Tp = np.eye(4); Tp[:3, 3] = p; Tm = np.eye(4); Tm[:3, 3] = -p
    return Tp @ R._exp(d) @ Tm @ C

def stride_model(s=4):
    V, N = R.part_model(); return V[::s], N[::s]

if __name__ == '__main__':
    out_path = sys.argv[1]
    C_true = R.look_at([-0.3, -0.25, 1.55], [0.25, -0.60, 1.12])
    Vs, Ns = stride_model(4)
    results, timings = [], []
    cfgs = {'mount2': (2., 0.2), 'mount5': (5., 0.5)}
    for row in [25, 50, 77]:
        G.set_state(row=row)
        T_true = true_T()
        clean = R.render_depth(C_true)
        for k in range(10):
            rng = np.random.default_rng(2201 + k)
            T0 = R.perturb_about(T_true, 15.0, 5.0, rng)
            noisy = stereo_noise(clean, rng)
            for name, (mt, mr) in cfgs.items():
                Cr = mount_err(np.random.default_rng(9000 + k), mt, mr, C_true)
                pts = R.backproject(noisy, Cr)
                t0 = time.perf_counter()
                res = R.register(pts, T0, Cr[:3, 3], model=(Vs, Ns))
                timings.append(time.perf_counter() - t0)
                m = R.pose_metrics(res['T'], T_true) if res['T'] is not None else None
                results.append(dict(row=row, draw=k, cfg=name, start_mm=float(1e3 * np.linalg.norm(T0[:3, 3] - T_true[:3, 3])),
                                    ok=res['ok'], reason=res['reason'], inliers=res['inliers'],
                                    inlier_fraction=res['inlier_fraction'], residual_mm=res['residual_mm'],
                                    correction_mm=res['correction_mm'], metrics=m))
        print('row', row, 'done', flush=True)
    vis = {}
    json.dump(dict(results=results, timings_s=timings, visibility=vis), open(out_path, 'w'), indent=1, default=float)
    print('median time per estimate s', float(np.median(timings)), 'n', len(timings), flush=True)
