"""Distances of the held part to the rack for a release run (bench9c/bench9d output), computed from the stored qpos.
Own function, written for the legs bench; the rack model is built as bench9d builds it (target_cart moved by rack_shift about the pelvis).
Reports: part to shelf at detection and at opening (mm, 0 = touching), smallest part to divider distance before the opening (mm)
with its time (sampled every 50 ms), and the first stored record in which the part touches the rack: time (s) and summed rack force (N).
The force is the stored value, not recomputed (a quasi-static recomputation with mj_forward disagreed with the run). Inputs: TRIM_ROOT (workcell folder). usage: release_distance.py CASE.npz  (prints JSON)"""
import os, sys, json
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot


def moved_model(root, shift, pelvis_xy):
    """Model with the destination rack moved as in bench9d (zero shift = the workcell model)."""
    m = mj.MjModel.from_xml_path(root + '/g1_free.xml'); tc = m.body('target_cart').id
    if any(shift):
        ry = Rot.from_euler('z', shift[2], degrees=True); piv = np.r_[pelvis_xy, 0.0]
        m.body_pos[tc] = ry.apply(m.body_pos[tc] - piv) + piv + np.array([shift[0], shift[1], 0.0]) / 1e3
        qc = (ry * Rot.from_quat(m.body_quat[tc][[1, 2, 3, 0]])).as_quat(); m.body_quat[tc] = qc[[3, 0, 1, 2]]
    return m


def release_distances(root, npz_path):
    z = np.load(npz_path, allow_pickle=True)
    shift = z['rack_shift'] if 'rack_shift' in z.files else np.zeros(3)          # bench9c files have no shift (rack as in the workcell)
    pel = z['pelvis0'][:2] if 'pelvis0' in z.files else z['qpos'][0][:2]
    m = moved_model(root, shift, pel); d = mj.MjData(m)
    part = m.body('part_S15').id; rack = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body('target_cart').id and m.geom_contype[g]]
    shelf = [g for g in rack if m.geom(g).name == 'target_row1_shelf']; divider = [g for g in rack if m.geom(g).name.startswith('target_divider')]
    walls = [g for g in rack if g not in shelf]; pg = [g for g in range(m.ngeom) if m.geom_bodyid[g] == part and m.geom_contype[g]]
    t, Q = z['t'], z['qpos']; fr = np.zeros(6)

    def gdist(idx_a, idx_b):
        best = (9e9, None)
        for k in idx_a:
            d.qpos[:] = Q[k]; mj.mj_kinematics(m, d)
            for a in pg:
                for b in idx_b:
                    v = mj.mj_geomDistance(m, d, a, b, 0.2, fr)
                    if v < best[0]: best = (float(v), k)
        return best

    def dist_at(tt, geoms):
        k = int(np.argmin(np.abs(t - tt))); return 1e3 * gdist([k], geoms)[0]
    out = {'t_det': float(z['t_det']), 't_open': float(z['t_open'])}
    if not (np.isfinite(out['t_det']) and np.isfinite(out['t_open'])):           # failed run: no detection or no opening
        out['note'] = 'no detection or no opening: distances at detection and opening not defined'
        return out
    out['part_shelf_at_detection_mm'] = round(dist_at(out['t_det'], shelf), 3)
    out['part_shelf_at_opening_mm'] = round(dist_at(out['t_open'], shelf), 3)
    pre = np.where(t < out['t_open'])[0]
    dv, kv = gdist(pre[::5], divider)                                   # every 50 ms before the opening
    out['part_divider_min_before_opening_mm'] = round(1e3 * dv, 3); out['part_divider_min_time_s'] = round(float(t[kv]), 3)
    # first contact of the part with a rack part other than the shelf, from the stored 10 ms records (summed rack force of the record;
    # records are sampled every 10 ms, so a shorter contact can be missed). Before the lowering only the divider can be touched.
    k_first = np.where(z['part_rack_N'] > 0)[0]
    if len(k_first):
        k = int(k_first[0]); out['first_part_rack_contact_s'] = round(float(t[k]), 3); out['first_part_rack_force_N'] = round(float(z['part_rack_N'][k]), 3)
    else:
        out['first_part_rack_contact_s'] = None
    out['part_rack_max_N_sampled'] = round(float(z['part_rack_N'].max()), 3)
    return out


if __name__ == '__main__':
    print(json.dumps(release_distances(os.environ['TRIM_ROOT'], sys.argv[1]), indent=1))
