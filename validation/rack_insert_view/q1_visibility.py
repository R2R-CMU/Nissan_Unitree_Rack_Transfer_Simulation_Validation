"""Question 1: visibility along the recorded route (simulation only, no noise, no estimator).

Mounts are fixed cameras with a 40 mm body (lens on its front face) and a 20 mm arm; the clamp to the rack is not
modelled. Wrist camera: right wrist, +40 mm y in the wrist frame, looking along the wrist x axis (as geom.py).
Tag boards: two 60 mm square plates on the header front (x = 0) above openings column 1 and column 2, row 1.
Per route sample (every 10th of 1515, i.e. 10 Hz): leading end x (max x of the part skin vertices), part pixels
visible (first hit is the part skin, stride-2 pixels, scaled x4), their surface class from the hit normal, and
the wrist camera's tag pixels. Clearances: mj_geomDistance from each mount body and arm to robot, part and rack.
Coverage (geometric, empty rack, rack geoms only as occluders): 18 openings = 6 columns x 3 rows; an opening is
covered when at least 50 percent of its 18 probe points (3x3 at the mouth and 3x3 at 0.10 m depth) are visible.
Output: npz and JSON into argv[1] (scratch).
"""
import json, sys, time
import numpy as np
import mujoco as mj
import scene as S
import render as R

OUT = sys.argv[1]
STEP = 10
PIX_STRIDE = 2
CAM_HALF = 0.02                 # 40 mm body
ARM = (0.03, 0.01, 0.01)        # 20 mm square arm, 60 mm long along x, behind the body

MOUNTS = {
    'M1_header': dict(cam=(-0.06, -0.2475, 1.36), aim=(0.25, -0.2475, 1.17)),
    'M2_post': dict(cam=(-0.06, -0.10, 1.17), aim=(0.25, -0.2475, 1.17)),
    'M3_sill': dict(cam=(-0.06, -0.2475, 0.98), aim=(0.25, -0.2475, 1.17)),
}
TAGS = {'tagA': (-0.2475, 1.355), 'tagB': (-0.3885, 1.355)}     # y, z on the header front, 60 mm plates
COLS = [-0.2475, -0.3885, -0.5295, -0.6705, -0.8115, -0.9525]    # opening centres in y (pitch 141 mm)
ROWS = [1.17, 0.884, 0.598]                                       # opening centres in z (3 rows, assumed)
HALF_Y, HALF_Z = 0.0705 - 0.015, 0.14 - 0.015                    # inset probe rectangle

boxes = []
for k, v in MOUNTS.items():
    c = np.array(v['cam'])
    body_c = c + np.array([-CAM_HALF, 0, 0])
    boxes.append((k, body_c, [CAM_HALF] * 3, [0.05, 0.05, 0.05, 1]))
    arm_c = c + np.array([-2 * CAM_HALF - ARM[0], 0, 0])
    boxes.append((k + '_arm', arm_c, ARM, [0.05, 0.05, 0.05, 1]))
for k, (y, z) in TAGS.items():
    boxes.append((k, [-0.0005, y, z], [0.0005, 0.03, 0.03], [0.95, 0.95, 0.95, 1]))

sc = S.Scene()
sc.augment(boxes)
m, d, cell = sc.m, sc.d, sc.cell
gid_skin = m.geom('part_S15_skin').id
rack_ids = [g for g in range(m.ngeom) if m.geom(g).name.startswith('target_')]
robot_ids = sorted(set(cell.arm_g + cell.body_g))
part_ids = sorted(set(cell.part_g))
rack_ids_all = sorted(set(cell.rack_g + cell.src_g))
stride_sel = np.array([v * R.W + u for v in range(0, R.H, PIX_STRIDE) for u in range(0, R.W, PIX_STRIDE)])


def part_vertices_world():
    V = m.mesh_vert[m.mesh_vertadr[m.geom_dataid[gid_skin]]:m.mesh_vertadr[m.geom_dataid[gid_skin]] + m.mesh_vertnum[m.geom_dataid[gid_skin]]]
    return (d.geom_xmat[gid_skin].reshape(3, 3) @ V.astype(float).T).T + d.geom_xpos[gid_skin]


def dist_min(a, b):
    best, arg = 1e9, None
    fromto = np.zeros(6)
    for x in a:
        for y in b:
            dd = mj.mj_geomDistance(m, d, x, y, 0.1, fromto)
            if dd < best:
                best, arg = dd, (m.geom(x).name, m.geom(y).name)
    return best, arg


def wrist_cam(sample_i):
    c = cell
    wp, wR = c.wrist()
    Tw = np.eye(4); Tw[:3, :3] = wR; Tw[:3, 3] = wp
    return Tw @ R.look_at([0, 0.04, 0], [1, 0.04, 0], up=(0, 0, 1))


def probes(ox, oy_c, oz_c):
    pts = []
    for x in (0.0, 0.10):
        for dy in (-HALF_Y, 0, HALF_Y):
            for dz in (-HALF_Z, 0, HALF_Z):
                pts.append([x, oy_c + dy, oz_c + dz])
    return np.array(pts)


def coverage(C):
    """Empty rack: rack and floor geoms only occlude. Returns covered count and per-opening visible share."""
    mask = np.array([1, 0, 0, 0, 0, 0], np.uint8)
    res = []
    for yc in COLS:
        for zc in ROWS:
            P = probes(0, yc, zc)
            pu, pv, pz = R.project(C, P)
            inframe = (pz > 0) & (pu >= 0) & (pu < R.W) & (pv >= 0) & (pv < R.H)
            share = 0
            for k, p in enumerate(P):
                if not inframe[k]:
                    continue
                dvec = p - C[:3, 3]; dist = np.linalg.norm(dvec); u = dvec / dist
                gid = np.array([[-1]], np.int32); dd = np.zeros((1, 1))
                mj.mj_multiRay(m, d, np.ascontiguousarray(C[:3, 3].reshape(3, 1)), np.ascontiguousarray(u.reshape(-1, 1)),
                               mask, True, -1, gid, dd, None, 1, R.CUTOFF)
                # line of sight: nothing hit before the probe point (6 mm tolerance)
                if gid[0, 0] < 0 or dd[0, 0] >= dist - 0.006:
                    share += 1
            res.append(share / len(P))
    res = np.array(res).reshape(len(COLS), len(ROWS))
    return int((res >= 0.5).sum()), res


def part_surface_class(nrm):
    nz = np.abs(nrm[:, 2]); nx = np.abs(nrm[:, 0])
    cls = np.full(len(nrm), 'side', dtype=object)
    cls[nz > 0.7] = 'top_bottom'
    cls[nx > 0.7] = 'end'
    return cls


summary = {'stride_px': PIX_STRIDE, 'step_samples': STEP, 'samples': int(len(sc.t)), 'mounts': {}}
rows = {}
t0 = time.time()
idx = np.arange(0, len(sc.t), STEP)
for name, v in MOUNTS.items():
    C = R.look_at(v['cam'], v['aim'])
    n_cov, cov_grid = coverage(C)
    summary['mounts'][name] = dict(cam=v['cam'], aim=v['aim'], openings_covered_of_18=n_cov,
                                   coverage_grid_rows_z_low_to_high_cols_y=np.round(cov_grid.T, 2).tolist())
    cl = {'body_rack_min': (1e9, None), 'body_robot_min': (1e9, None), 'body_part_min': (1e9, None),
          'arm_rack_min': (1e9, None), 'arm_robot_min': (1e9, None), 'arm_part_min': (1e9, None)}
    acc = {'lead_x': [], 'part_px': [], 'part_end': [], 'part_tb': [], 'part_side': [], 'in_frame_frac': []}
    body_g = m.geom(name).id
    arm_g = m.geom(name + '_arm').id
    for i in idx:
        sc.set_part(i, sc.part_T(i))
        # clearances (collision geoms)
        for gname, gg in (('body', body_g), ('arm', arm_g)):
            for tag, other in (('rack', rack_ids_all), ('robot', robot_ids), ('part', part_ids)):
                dd, arg = dist_min([gg], other)
                key = '%s_%s_min' % (gname, tag)
                if dd < cl[key][0]:
                    cl[key] = (dd, (int(i), arg))
        # part visibility
        C_i = C
        z, gid, nrm = R.cast(m, d, C_i, stride_sel, want_normal=True)
        is_part = gid == gid_skin
        npart = int(is_part.sum())
        acc['part_px'].append(npart * PIX_STRIDE * PIX_STRIDE)
        cls = part_surface_class(nrm[is_part]) if npart else np.array([])
        acc['part_end'].append(int((cls == 'end').sum()) * 4 if npart else 0)
        acc['part_tb'].append(int((cls == 'top_bottom').sum()) * 4 if npart else 0)
        acc['part_side'].append(int((cls == 'side').sum()) * 4 if npart else 0)
        Vw = part_vertices_world()
        acc['lead_x'].append(float(Vw[:, 0].max()))
        u, vv, zz = R.project(C_i, Vw)
        inf = (zz > 0) & (u >= 0) & (u < R.W) & (vv >= 0) & (vv < R.H)
        acc['in_frame_frac'].append(float(inf.mean()))
    rows[name] = {k: np.array(vv_) for k, vv_ in acc.items()}
    summary['mounts'][name]['clearance_min_mm'] = {k: (None if vv_[1] is None else dict(
        mm=round(1e3 * vv_[0], 2), at_sample=vv_[1][0], pair=vv_[1][1])) for k, vv_ in cl.items()}
    print(name, 'done', round(time.time() - t0, 1), flush=True)

# wrist camera tag visibility
tag_ids = {k: m.geom(k).id for k in TAGS}
wr = {'tagA_px': [], 'tagB_px': [], 'incid_deg_A': [], 'lead_x': []}
for i in idx:
    sc.set_part(i, sc.part_T(i))
    Cw = wrist_cam(i)
    z, gid, nrm = R.cast(m, d, Cw, stride_sel, want_normal=True)
    for k in TAGS:
        msk = gid == tag_ids[k]
        wr[k + '_px'].append(int(msk.sum()) * 4)
    msk = gid == tag_ids['tagA']
    if msk.any():
        vd = R.pixel_dirs()[stride_sel][msk] @ Cw[:3, :3].T
        cosv = np.abs(np.einsum('ij,ij->i', vd, nrm[msk]))
        wr['incid_deg_A'].append(float(np.degrees(np.arccos(np.clip(np.median(cosv), -1, 1)))))
    else:
        wr['incid_deg_A'].append(np.nan)
    wr['lead_x'].append(float(part_vertices_world()[:, 0].max()))
np.savez(OUT + '/q1_rows.npz', idx=idx, t=sc.t[idx], wrist_tagA_px=np.array(wr['tagA_px']),
         wrist_tagB_px=np.array(wr['tagB_px']), wrist_incid_A=np.array(wr['incid_deg_A']),
         **{f'{k}_{kk}': vv_ for k, dd_ in rows.items() for kk, vv_ in dd_.items()})
summary['wrist_tags'] = dict(tagA_px_min_max_median=[int(np.min(wr['tagA_px'])), int(np.max(wr['tagA_px'])),
                             float(np.median(wr['tagA_px']))],
                             tagB_px_max=int(np.max(wr['tagB_px'])),
                             incidence_deg_A_median=float(np.nanmedian(wr['incid_deg_A'])),
                             samples_with_tagA=int(np.sum(np.array(wr['tagA_px']) > 0)),
                             samples_with_tagB=int(np.sum(np.array(wr['tagB_px']) > 0)))
with open(OUT + '/q1_summary.json', 'w') as f:
    json.dump(summary, f, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
print('wrote', OUT, 'seconds', round(time.time() - t0, 1))
