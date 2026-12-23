"""Step 1 driver: positive control (noise-free render, start 2 mm / 0.3 deg) and negative controls
(start 141 mm away; image without the part). Rules in RENDER_NOTES.md. Writes JSON to argv[1]."""
import json, sys
import numpy as np
import geom as G
import rack_fit as R

def true_part_T():
    T = np.eye(4)
    T[:3, :3] = G.D.xmat[G.PART_BODY].reshape(3, 3)
    T[:3, 3] = G.D.xpos[G.PART_BODY]
    return T

def run_row(row, starts, rng_seed):
    rng = np.random.default_rng(rng_seed)
    G.set_state(row=row)
    T_true = true_part_T()
    C = R.look_at([-0.3, -0.25, 1.55], [0.25, -0.60, 1.12])
    depth = R.render_depth(C)
    pts = R.backproject(depth, C)
    out = []
    for k in range(starts):
        T0 = R.perturb(T_true, 2.0, 0.3, rng)
        res = R.register(pts, T0, C[:3, 3])
        m = R.pose_metrics(res['T'], T_true) if res['T'] is not None else None
        out.append(dict(kind='pos', row=row, draw=k, start_mm=float(1e3 * np.linalg.norm(T0[:3, 3] - T_true[:3, 3])),
                        ok=res['ok'], reason=res['reason'], inliers=res['inliers'], inlier_fraction=res['inlier_fraction'],
                        residual_mm=res['residual_mm'], correction_mm=res['correction_mm'], metrics=m))
    return out, pts, C, T_true

if __name__ == '__main__':
    out_path = sys.argv[1]
    results = []
    cam_err = R.verify_camera(R.look_at([-0.3, -0.25, 1.55], [0.25, -0.60, 1.12]))
    results.append(dict(kind='camera_readback', pos_err_m=float(cam_err[0]), axis_err_rad=float(cam_err[1])))
    for row in [25, 70, 77]:
        rows, pts, C, T_true = run_row(row, 5, 2101 + row)
        results += rows
        # negative 1: start 141 mm away (planner lattice pitch), direction +y
        G.set_state(row=row)
        T0 = T_true.copy(); T0[:3, 3] = T0[:3, 3] + np.array([0., 0.141, 0.])
        res = R.register(pts, T0, C[:3, 3])
        results.append(dict(kind='neg_141mm', row=row, ok=res['ok'], reason=res['reason'], inliers=res['inliers'],
                            inlier_fraction=res['inlier_fraction'], residual_mm=res['residual_mm'],
                            correction_mm=res['correction_mm']))
        # negative 2: image without the part, start 2 mm / 0.3 deg from truth
        G.set_state(row=row)
        depth = R.render_depth(C, hide_part=True)
        pts0 = R.backproject(depth, C)
        res = R.register(pts0, R.perturb(T_true, 2.0, 0.3, np.random.default_rng(7)), C[:3, 3])
        results.append(dict(kind='neg_nopart', row=row, ok=res['ok'], reason=res['reason'], inliers=res['inliers'],
                            inlier_fraction=res['inlier_fraction'], residual_mm=res['residual_mm'],
                            correction_mm=res['correction_mm']))
        print('row', row, 'done', flush=True)
    json.dump(results, open(out_path, 'w'), indent=1, default=float)
    for r in results:
        print(r)
