"""One-factor follow-up after the combined step 2 refused every draw: row 25, 10 draws (seeds 2201 to 2210),
same stereo depth noise, same draws. Two single factors: (a) start 2.2 mm / 0.3 deg with mount 2 mm / 0.2 deg,
(b) start 15 mm / 5 deg with no mount error. Writes JSON to argv[1]."""
import json, sys
import numpy as np
import geom as G
import rack_fit as R
import step2 as S

if __name__ == '__main__':
    C_true = R.look_at([-0.3, -0.25, 1.55], [0.25, -0.60, 1.12])
    Vs, Ns = S.stride_model(4)
    G.set_state(row=25); T_true = S.true_T()
    clean = R.render_depth(C_true)
    out = []
    for k in range(10):
        rng = np.random.default_rng(2201 + k)
        T_s = R.perturb_about(T_true, 2.2, 0.3, rng)
        T_b = R.perturb_about(T_true, 15.0, 5.0, np.random.default_rng(2201 + k))
        noisy = S.stereo_noise(clean, np.random.default_rng(2201 + k + 500))
        for name, T0, Cr in [('a_start2.2_mount2', T_s, S.mount_err(np.random.default_rng(9000 + k), 2., 0.2, C_true)),
                             ('b_start15_nomount', T_b, C_true)]:
            res = R.register(R.backproject(noisy, Cr), T0, Cr[:3, 3], model=(Vs, Ns))
            m = R.pose_metrics(res['T'], T_true) if res['T'] is not None else None
            out.append(dict(factor=name, draw=k, ok=res['ok'], reason=res['reason'], inlier_fraction=res['inlier_fraction'],
                            residual_mm=res['residual_mm'], metrics=m))
    json.dump(out, open(sys.argv[1], 'w'), indent=1, default=float)
    for x in out:
        print(x['factor'], x['draw'], x['ok'], x['reason'], round(x['inlier_fraction'], 3), x['metrics'] and {k: round(float(v), 3) for k, v in x['metrics'].items()})
