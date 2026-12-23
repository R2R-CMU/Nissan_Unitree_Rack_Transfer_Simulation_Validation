"""Question 2 runner (simulation only). Two cameras: 'sill' (M3, under the row-1 shelf) and 'outside' (1.0 m in
front of column 6, aimed at D01; covers 16 of 18 openings geometrically). Per case (route sample at a lead-end
depth): truth depth rendered once; empty-rack reference rendered once (robot and part removed).
Draw kinds:
  real    part in slot (truth), start = truth + draw (3 mm p95 translation, 1.2 deg p95 rotation, and a turn
          about the grip with far-end displacement uniform 0 to 8 mm; axis perpendicular to the lever)
  off20   part really 20 mm off (lateral, image rendered with the part moved), start as in real
  absent  part not in the image (robot present), start as in real
Camera error: per-axis normal about the camera centre (config 1 mm / 0.1 deg, 2 mm / 0.2 deg).
argv: camera (sill|outside), kinds (comma list), seed0, n_draws, out.json
"""
import json, sys, time
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import scene as S, render as R, noise as N, fit as F

CAM_NAME, KINDS, SEED0, NDRAW, OUT = sys.argv[1], sys.argv[2].split(','), int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
CAMS = {'sill': ((-0.06, -0.2475, 0.98), (0.25, -0.2475, 1.17)),
        'outside': ((-1.0, -0.8115, 0.7), (0.25, -0.2475, 1.17))}
CAM, AIM = CAMS[CAM_NAME]
CASES_LEAD = [0.00, 0.05, 0.10, 0.20]
MOUNT_CFG = {'mount1': (1.0, 0.1), 'mount2': (2.0, 0.2)}
FAR_MM = (0.0, 8.0)
OFF_MM = 20.0
KIND_ID = {'real': 0, 'off20': 1, 'absent': 2}

boxes = [('cam_body', np.array(CAM) + np.array([-0.02, 0, 0]), [0.02] * 3, [0.05, 0.05, 0.05, 1])]
TAGS = {'tagA': (-0.2475, 1.355), 'tagB': (-0.3885, 1.355)}
for k, (y, z) in TAGS.items():
    boxes.append((k, [-0.0005, y, z], [0.0005, 0.03, 0.03], [0.95, 0.95, 0.95, 1]))

sc = S.Scene()
sc.augment(boxes)
m, d, cell, ir = sc.m, sc.d, sc.cell, sc.ir
gid_skin = m.geom('part_S15_skin').id
part_body = m.body('part_S15').id
Vskin, _ = F.part_skin(m, gid_skin)
far_pt = Vskin[int(np.argmax(np.linalg.norm(Vskin, axis=1)))]
L_far = float(np.linalg.norm(far_pt))
Vp, Np = F.part_dense(m, gid_skin)
PIV = sc.W0[:3, 3].copy()
AX = S.TURN_AXIS_W
C_true = R.look_at(CAM, AIM)
skip = ('target_', 'source_', 'floor', 'cam_', 'tag', 'part_S15')
robot_ids = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and m.geom_bodyid[g] != part_body
             and not m.geom(g).name.startswith(skip)]
vis_group = {g: int(m.geom_group[g]) for g in robot_ids}


def lead_x_of(i):
    sc.set_part(i, sc.part_T(i))
    gm = m.mesh_vertadr[m.geom_dataid[gid_skin]]; gn = m.mesh_vertnum[m.geom_dataid[gid_skin]]
    V = (d.geom_xmat[gid_skin].reshape(3, 3) @ m.mesh_vert[gm:gm + gn].astype(float).T).T + d.geom_xpos[gid_skin]
    return float(V[:, 0].max())


def pick_samples():
    idx = np.arange(0, len(sc.t), 5)
    lead = np.array([lead_x_of(i) for i in idx])
    return [int(idx[int(np.argmin(np.abs(lead - tgt)))]) for tgt in CASES_LEAD]


def render_case(i):
    """Returns truth image (part in slot), off-image (part moved 20 mm laterally), absent image (part hidden),
    empty-rack reference, wrist pose."""
    T_true = sc.part_T(i)
    sc.set_part(i, T_true)
    z_true, _ = R.depth_image(m, d, C_true)
    T_off = T_true.copy(); T_off[1, 3] += OFF_MM * 1e-3
    sc.set_part(i, T_off)
    z_off, _ = R.depth_image(m, d, C_true)
    hidden = T_true.copy(); hidden[:3, 3] = [5., 5., 5.]
    sc.set_part(i, hidden)
    z_abs, _ = R.depth_image(m, d, C_true)
    for g in robot_ids:
        m.geom_group[g] = 5
    z_bg, _ = R.depth_image(m, d, C_true)
    for g in robot_ids:
        m.geom_group[g] = vis_group[g]
    sc.set_part(i, T_true)
    wp, wR = cell.wrist()
    Tw = np.eye(4); Tw[:3, :3] = wR; Tw[:3, 3] = wp
    return dict(true=z_true, off=z_off, absent=z_abs), z_bg, Tw


def start_pose(rng, T_true, Tw):
    """Turn about the grip: far-end displacement uniform 0 to 8 mm; the rotation axis is the recorded axis with
    its lever component removed (perpendicular to the lever to the far vertex, in the wrist frame)."""
    d_far = rng.uniform(*FAR_MM) * 1e-3
    W0 = sc.W0
    lever = W0[:3, :3] @ far_pt                          # far vertex relative to the grip (part origin), wrist frame
    lever = lever / np.linalg.norm(lever)
    ax = AX - (AX @ lever) * lever
    ax = ax / np.linalg.norm(ax)
    ang = np.sign(rng.normal()) * d_far / L_far
    Wt = ir.inhand_pose(W0, 1.0, {'axis': ax, 'pivot': PIV, 'rate': ang})
    return N.start_error(rng, Tw @ Wt), dict(turn_far_mm=1e3 * d_far, turn_axis_perp_dot=float(ax @ lever))


def rot_angle_deg(Ra):
    return float(np.degrees(np.linalg.norm(Rot.from_matrix(Ra).as_rotvec())))


def run():
    t0 = time.time()
    samples = pick_samples()
    res = dict(camera=CAM_NAME, cam=CAM, aim=AIM, kinds=KINDS, seed0=SEED0, ndraw=NDRAW, far_len_mm=1e3 * L_far,
               cases=[], draws=[])
    for ci, i in enumerate(samples):
        imgs, z_bg, Tw = render_case(i)
        T_true = sc.part_T(i)
        res['cases'].append(dict(sample=i, t=float(sc.t[i]), lead_x_m=lead_x_of(i)))
        for kind in KINDS:
            zimg = imgs['absent'] if kind == 'absent' else (imgs['off'] if kind == 'off20' else imgs['true'])
            for cfg, (st, sr) in MOUNT_CFG.items():
                for k in range(NDRAW):
                    seed = SEED0 * 100000 + ci * 10000 + KIND_ID[kind] * 2000 + k * 2 + (0 if cfg == 'mount1' else 1)
                    rng = np.random.default_rng(seed)
                    T0, extra = start_pose(rng, T_true, Tw)
                    C_est = N.mount_error(rng, st, sr, C_true)
                    z_obs = N.stereo_noise(zimg, rng)
                    z_b = N.stereo_noise(z_bg, rng)
                    ts = time.perf_counter()
                    out = F.fit(z_obs, z_b, C_est, T0, Vp, Np, C_est[:3, 3], far_pt)
                    el = time.perf_counter() - ts
                    rec = dict(case=ci, kind=kind, cfg=cfg, k=k, seed=int(seed), accepted=bool(out['ok']),
                               reason=out['reason'], fit_s=el, **extra)
                    if out['ok']:
                        Te = out['T']
                        rec['origin_mm'] = 1e3 * float(np.linalg.norm(Te[:3, 3] - T_true[:3, 3]))
                        rec['far_mm'] = 1e3 * float(np.linalg.norm(Te[:3, :3] @ far_pt + Te[:3, 3]
                                                                   - T_true[:3, :3] @ far_pt - T_true[:3, 3]))
                        rec['rot_deg'] = rot_angle_deg(Te[:3, :3] @ T_true[:3, :3].T)
                        rec['wrong'] = bool(rec['far_mm'] > 3.0)
                    res['draws'].append(rec)
        print('case', ci, 'sample', i, 'lead %.3f' % res['cases'][-1]['lead_x_m'], 'draws', len(res['draws']),
              'sec', round(time.time() - t0, 1), flush=True)
        with open(OUT, 'w') as f:
            json.dump(res, f, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    print('done', round(time.time() - t0, 1), flush=True)


if __name__ == '__main__':
    run()
