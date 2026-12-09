"""Score FoundationPose on the realistic benchmark (data_real). Reads fpreal_<level>_<mode>.json (runner rows) and
fpreal_<level>_<mode>_poses.json (poses recorded by run_real_fp.py). Scoring only; never used by the estimator.

Two errors per accepted view:
  cam   : camera-frame, pose vs truth T_part_cam (same as the runner's err_mm / err_deg, recomputed here).
  robot : world pose the pipeline would act on = T_cam_BELIEVED @ pose_est, vs the true world pose T_part.
Gate (as RESULTS.md): mask >= 300 px (mask as saved, after noise and the largest-component step), and for hand head
views the mask must not touch the image border. Failed rows (error set) are not accepted.
Usage: score_real.py [out.md-table-to-stdout]"""
import json, os, sys, numpy as np
PB = '/home/r2r/.local/share/r2r-grasp-lib/posebench'
MODES = ['o', 'hand', 'placed']; LEVELS = ['reg', 'dr']; CAMS = ['head', 'wrist']

def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))

def stats(x):
    x = np.asarray([v for v in x if v is not None and np.isfinite(v)], float)
    if not len(x):
        return None
    return dict(med=float(np.median(x)), p90=float(np.percentile(x, 90)), max=float(x.max()),
                share10=float(np.mean(x < 10)), n=len(x))

def fmt(s, key='med'):
    return '-' if s is None else f"{s[key]:.1f}"

out = []
summary = {}
for level in LEVELS:
    for mode in MODES:
        rp = f'{PB}/fpreal_{level}_{mode}.json'; pp = f'{PB}/fpreal_{level}_{mode}_poses.json'
        if not os.path.exists(rp):
            continue
        rows = json.load(open(rp))
        if not os.path.exists(pp):
            print('missing poses file', pp, file=sys.stderr); continue
        poses = json.load(open(pp))
        for cam in CAMS:
            R = [r for r in rows if (r['cam'] == cam)]
            acc = []
            for r in R:
                if r.get('error') or r.get('err_mm') is None:
                    continue
                z = np.load(r['file'], allow_pickle=True)
                M = z['mask'].astype(bool)
                if M.sum() < 300:
                    continue
                if mode == 'hand' and cam == 'head' and (M[0].any() or M[-1].any() or M[:, 0].any() or M[:, -1].any()):
                    continue
                P = np.asarray(poses[os.path.abspath(r['file'])])
                Tcam_est = z['T_cam']; Tw_true = z['T_part']; Tc_true_cam = z['T_part_cam']
                # camera-frame error, recomputed from the recorded pose
                cam_mm = float(np.linalg.norm(P[:3, 3] - Tc_true_cam[:3, 3]) * 1000)
                cam_deg = rot_deg(P[:3, :3].T @ Tc_true_cam[:3, :3])
                # robot-relative: estimate mapped to world with the BELIEVED camera pose
                Tw_est = Tcam_est @ P
                rob_mm = float(np.linalg.norm(Tw_est[:3, 3] - Tw_true[:3, 3]) * 1000)
                rob_deg = rot_deg(Tw_est[:3, :3].T @ Tw_true[:3, :3])
                acc.append((cam_mm, cam_deg, rob_mm, rob_deg))
            a = np.array(acc) if acc else np.zeros((0, 4))
            cm = stats(a[:, 0]) if len(a) else None; cd = stats(a[:, 1]) if len(a) else None
            rm = stats(a[:, 2]) if len(a) else None; rd = stats(a[:, 3]) if len(a) else None
            summary[(level, mode, cam)] = dict(views=len(R), accepted=len(acc), cam_mm=cm, cam_deg=cd, rob_mm=rm, rob_deg=rd)
lines = ['| level | mode | camera | views | accepted | cam-frame mm med / p90 / max | cam share <10 mm | cam deg med / p90 | robot-rel mm med / p90 / max | robot share <10 mm | robot deg med / p90 |',
         '|---|---|---|---|---|---|---|---|---|---|---|']
for (level, mode, cam), s in summary.items():
    cm, cd, rm, rd = s['cam_mm'], s['cam_deg'], s['rob_mm'], s['rob_deg']
    f3 = lambda x: '-' if x is None else f"{x['med']:.1f} / {x['p90']:.1f} / {x['max']:.1f}"
    sh = lambda x: '-' if x is None else f"{100 * x['share10']:.0f}%"
    dg = lambda x: '-' if x is None else f"{x['med']:.1f} / {x['p90']:.1f}"
    lines.append(f"| {level} | {mode} | {cam} | {s['views']} | {s['accepted']} | {f3(cm)} | {sh(cm)} | {dg(cd)} | {f3(rm)} | {sh(rm)} | {dg(rd)} |")
print('\n'.join(lines))
