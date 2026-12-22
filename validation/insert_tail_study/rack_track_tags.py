"""Optional tag model for the destination rack (NOTES 39bq, task 4). Development; offline; a MODEL, not a measurement.

Tags are allowed on the rack only, never on parts. This script answers two questions with truth used only to
render and to place the ideal tag in the simulator:
 (a) where a 60 mm tag centred on candidate points of the rack front plane (x = 0, the robot side) would be
     visible to the head and wrist cameras at the hold frames (in the image, in range, not occluded by the robot or
     the held part, incidence below 60 deg), and
 (b) the per-frame pose noise of the tag pose (cv2 IPPE square PnP from four corners with ASSUMED Gaussian corner
     noise) and the change error that a tag would give over 4.3 s if frames were independent.

Usage: TRIM_ROOT=<root> rack_track_tags.py --npz <cached hold rows> --sigma-px 0.3 --draws 300 --out <json>
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

os.environ.setdefault('MUJOCO_GL', 'egl')
import cv2  # noqa: E402
import mujoco as mj  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from trimstack import rack_track as rt  # noqa: E402
from validation.insert_tail_study import rack_track_study as S  # noqa: E402

TAG_M = 0.060                       # ideal size, as trimstack/handeye.py TAG_SIZE_M (60 mm AprilTag, 36h11)


def flat_front_candidates(rack):
    """Candidate tag centres (world y, z) on the robot-facing front face of the rack (x = 0, normal -x) where all four
    corners of a 60 mm tag lie on one CAD face: rays cast from x = -1 along +x hit x = 0 with normal -x. CAD only."""
    rr = S.rr
    out = []
    h = TAG_M / 2.
    for y in np.arange(-1.00, -0.20, 0.02):
        for z in np.arange(0.45, 1.40, 0.02):
            ok = True
            for (a, b) in ((-h, h), (h, h), (h, -h), (-h, -h)):
                O = np.array([-1.0, y + a, z + b])
                t, n = rr.raycast(rack, O, np.array([[1.0, 0.0, 0.0]]))
                if not np.isfinite(t[0]) or abs(O[0] + t[0]) > 0.002 or abs(n[0, 0] + 1.0) > 1e-6:
                    ok = False
                    break
            if ok:
                out.append((round(float(y), 3), round(float(z), 3)))
    return out


CANDIDATES = []
FRAME_HZ_IDX = 10                   # 10 Hz frames (cached rows are 100 Hz)


def tag_corners(c_yz):
    y0, z0 = c_yz
    h = TAG_M / 2.
    pts = []
    for (a, b) in ((-h, h), (h, h), (h, -h), (-h, -h)):
        pts.append([0.0, y0 + a, z0 + b])
    return np.array(pts, float)


def tag_frame_T(c_yz):
    """Tag frame: origin at the tag centre; x = world y, y = world z, z = world x (the rack normal)."""
    T = np.eye(4)
    T[:3, :3] = np.column_stack(([0., 1., 0.], [0., 0., 1.], [1., 0., 0.]))
    T[:3, 3] = [0., c_yz[0], c_yz[1]]
    return T


def visible(depth, K, Rc, pc, c_yz):
    """Visibility of a tag centred at c_yz on x = 0 with normal (1, 0, 0) pointing into the workcell from the rack
    front; the robot side sees it, so the normal toward the camera is (-1, 0, 0)."""
    centre = tag_corners(c_yz).mean(axis=0)
    v = centre - pc
    dist = np.linalg.norm(v)
    cosinc = abs(np.dot(v / dist, [1., 0., 0.]))
    Rcw = Rc.T
    pcam = (centre - pc) @ Rc                       # camera coordinates (x right, y up, -z forward)
    if pcam[2] >= 0:
        return dict(vis=False, why='behind')
    u = K[0, 0] * pcam[0] / -pcam[2] + K[0, 2]
    w = -K[1, 1] * pcam[1] / -pcam[2] + K[1, 2]
    H, W = depth.shape
    if not (0 <= u < W and 0 <= w < H):
        return dict(vis=False, why='outside', dist=float(dist))
    ui, wi = int(round(u)), int(round(w))
    win = depth[max(wi - 3, 0):wi + 4, max(ui - 3, 0):ui + 4]
    dval = np.median(win[(win > 0.15) & (win < 3.)]) if np.any((win > 0.15) & (win < 3.)) else np.nan
    if not np.isfinite(dval) or abs(dval - (-pcam[2])) > 0.02:
        return dict(vis=False, why='occluded_or_not_rack', dist=float(dist), depth_obs=float(dval) if np.isfinite(dval) else None)
    if np.degrees(np.arccos(min(cosinc, 1.))) > 60.:
        return dict(vis=False, why='incidence', dist=float(dist))
    return dict(vis=True, why='', dist=float(dist), px=[float(u), float(w)])


def pnp_error(c_yz, Rc, pc, K, sigma_px, rng, draws):
    """Camera pose error in the world frame from a noisy tag observation (IPPE square PnP)."""
    W = tag_corners(c_yz)
    # world -> camera: X_c = Rc^T (X - pc), then pinhole projection (camera looks along -z, image y down)
    Xc = (W - pc) @ Rc
    img = np.column_stack((K[0, 0] * Xc[:, 0] / -Xc[:, 2] + K[0, 2], -K[1, 1] * Xc[:, 1] / -Xc[:, 2] + K[1, 2]))
    # object points in the tag frame (planar, z = 0, origin at the tag centre)
    obj = np.column_stack((W[:, 1] - c_yz[0], W[:, 2] - c_yz[1], np.zeros(4)))
    T_tag_world = tag_frame_T(c_yz)
    errs, flips = [], 0
    for _ in range(draws):
        noisy = img + rng.normal(0, sigma_px, img.shape)
        ok, rvec, tvec, rep = cv2.solvePnPGeneric(obj, noisy.astype(np.float64), K.astype(np.float64), None,
                                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or len(rvec) == 0:
            continue
        best = int(np.argmin(rep)) if rep is not None and len(rep) == len(rvec) else 0
        R_tc, _ = cv2.Rodrigues(rvec[best])
        T_cam_tag = np.eye(4)
        T_cam_tag[:3, :3] = R_tc
        T_cam_tag[:3, 3] = tvec[best].ravel()
        # camera pose in the tag frame, then in the world frame (tag frame axes known)
        T_tag_cam = np.linalg.inv(T_cam_tag)
        T_world_cam = T_tag_world @ T_tag_cam
        # error of the camera origin in world coordinates
        e = T_world_cam[:3, 3] - pc
        errs.append(e)
    errs = np.asarray(errs)
    return errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--npz', required=True)
    ap.add_argument('--sigma-px', type=float, default=0.3)
    ap.add_argument('--draws', type=int, default=300)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    root = os.environ['TRIM_ROOT']
    H = dict(np.load(a.npz))
    k10 = (H['t'] - S.HOLD_T0) * 10.
    idx = np.nonzero((np.abs(k10 - np.round(k10)) < 0.02) & (k10 > -0.5) & (H['t'] <= S.HOLD_T1 + 1e-6))[0]
    ms = S.build_model(root, None)
    S.set_groups(ms)
    ds = mj.MjData(ms)
    rend = mj.Renderer(ms, height=S.IMG[0], width=S.IMG[1], max_geom=8000)
    K = S.K
    flat = flat_front_candidates(S.rack_from_model(ms))
    # all flat candidates are scored (no subsampling)

    CANDS = flat
    CANDIDATES[:] = CANDS
    res_flat = dict(n_flat=len(flat), used=len(CANDS))
    rng = np.random.default_rng(39)
    res = dict(tag_m=TAG_M, sigma_px=a.sigma_px, draws=a.draws, candidates={}, flat=res_flat)
    per_frame = {cam: {str(c): [] for c in CANDIDATES} for cam in ('head', 'wrist')}
    for j, i in enumerate(idx):
        S.set_truth(ms, ds, H, i)
        t_rel = round(float(H['t'][i]) - S.HOLD_T0, 3)
        for cam, cn in (('head', 'g1_head_rgb'), ('wrist', 'wrist_cam')):
            dep = S.render(rend, ms, ds, cn, [0, 1, 2, 3])
            Rc, pc = S.cam_truth(ms, ds, cn)
            for c in CANDIDATES:
                v = visible(dep, K, Rc, pc, c)
                per_frame[cam][str(c)].append(dict(t=t_rel, **{k: v[k] for k in ('vis', 'why')}, dist=v.get('dist')))
    for cam in ('head', 'wrist'):
        for c in CANDIDATES:
            rows = per_frame[cam][str(c)]
            nvis = sum(1 for r in rows if r['vis'])
            res['candidates'].setdefault(str(c), {})[cam] = dict(frames=len(rows), visible=nvis,
                                                  windows_0_5=sum(1 for r in rows if r['vis'] and r['t'] <= 5.0),
                                                  windows_10_20=sum(1 for r in rows if r['vis'] and r['t'] >= 10.0),
                                                  reasons={w: sum(1 for r in rows if r['why'] == w) for w in
                                                           set(r['why'] for r in rows)})
    # per-frame PnP error for a visible candidate at two times (one per window set), both cameras
    res['pnp'] = {}
    for cam, cn in (('head', 'g1_head_rgb'), ('wrist', 'wrist_cam')):
        for t_pick in (8.6, 13.0):
            i = idx[int(np.argmin(np.abs(H['t'][idx] - (S.HOLD_T0 + t_pick))))]
            S.set_truth(ms, ds, H, i)
            dep = S.render(rend, ms, ds, cn, [0, 1, 2, 3])
            Rc, pc = S.cam_truth(ms, ds, cn)
            best = None
            for c in CANDIDATES:
                v = visible(dep, K, Rc, pc, c)
                if v['vis'] and (best is None or v['dist'] < best[1]):
                    best = (c, v['dist'])
            if best is None:
                res['pnp'][f'{cam}_t{t_pick}'] = dict(visible_candidate=None)
                continue
            errs = pnp_error(best[0], Rc, pc, K, a.sigma_px, rng, a.draws)
            sd = errs.std(axis=0) * 1000
            med = np.median(np.abs(errs), axis=0) * 1000
            p95 = np.percentile(np.abs(errs), 95, axis=0) * 1000
            res['pnp'][f'{cam}_t{t_pick}'] = dict(candidate=best[0], dist_m=float(best[1]), n_ok=int(len(errs)),
                                                  sd_mm=sd.round(3).tolist(), median_abs_mm=med.round(3).tolist(),
                                                  p95_abs_mm=p95.round(3).tolist(),
                                                  change_p95_mm_if_indep=(1.96 * np.sqrt(2) * sd).round(3).tolist())
    json.dump(res, open(a.out, 'w'), indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    print(json.dumps(res, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))[:4000])


if __name__ == '__main__':
    main()
