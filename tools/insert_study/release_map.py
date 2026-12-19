"""Robot-free release map (physics, no hand): free trim (--part, default part1) released in destination slot (--slot, default D01) at a set trailing-end x, roll
90 (nominal) or roll 90 plus 4 deg pitch, laterally centred, bottom 2 mm above the floor; free settle 2.5 s. Uses the
settle-study harness (imported, not modified): compile_slot, body_cloud, placed, origin, simulate, set_profile.
Per case: final pose (long-axis elevation, rotation from release, lowest point over floor, trailing pad x), stable/inside,
partner fields, and the number of distinct final poses across seeds.
Usage: python -B tools/insert_study/release_map.py --harness /home/r2r/nissan-dev-Dvv5A9WN --out DIR
Scratch output only (the caller chooses DIR)."""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj

ap = argparse.ArgumentParser()
ap.add_argument('--harness', default='/home/r2r/nissan-dev-Dvv5A9WN')
ap.add_argument('--out', required=True)
ap.add_argument('--slot', default='D01')
ap.add_argument('--seeds', default='0,1,2', help='jitter seeds (comma list)')
ap.add_argument('--settle-s', type=float, default=None, help='free settle time (s); default: harness SETTLE_S')
ap.add_argument('--part', default='part1', help='free trim family: part1, part2 or part3')
ap.add_argument('--xs', default='', help='comma list of trailing-end x (mm); default: the standard map')
ap.add_argument('--tilts', default='', help='comma list of tilt names (roll90, roll90_pitch4, flat); default roll90,roll90_pitch4')
args = ap.parse_args()
sys.path.insert(0, args.harness)
import settle_study as S

XS = [float(v) for v in args.xs.split(',')] if args.xs else [-113, -90, -70, -50, -35, -29, -20, -10, 0, 6]
TILTS = {'roll90': [90, 0, 0], 'roll90_pitch4': [90, 4, 0], 'flat': [0, 0, 0]}
DEFAULT_TILTS = ['roll90', 'roll90_pitch4']
SEEDS = [int(v) for v in args.seeds.split(',')]
PAD_OVER_MM = 5.0


def trailing_pad_x(v, p_slot, R):
    """Bottom-face trailing point (slot frame, m): min x of vertices within 2 mm of the lowest vertex."""
    W = v @ R.T + p_slot
    zmin = W[:, 2].min()
    bottom = W[W[:, 2] < zmin + 0.002]
    return float(bottom[:, 0].min()), float(zmin)


def cluster_count(rows, tol_x=2.0, tol_tilt=1.0, tol_z=2.0):
    reps = []
    for r in rows:
        key = (r['trailing_pad_x_mm'], r['long_axis_elev_deg'], r['lowest_over_floor_mm'])
        if not any(abs(key[0] - k[0]) < tol_x and abs(key[1] - k[1]) < tol_tilt and abs(key[2] - k[2]) < tol_z for k in reps):
            reps.append(key)
    return len(reps)


scene = S.manifest()


def compile_slot_part(scene, slot_index, part_id=args.part):
    """settle_study.compile_slot with the free part selectable (the harness hardcodes part1; harness file not modified)."""
    import xml.etree.ElementTree as ET
    import mujoco as _mj
    dest = scene["racks"][1]
    part = next(p for p in scene["parts"] if p["id"] == part_id)
    p = dict(part, id="scanned")
    root = ET.Element("mujoco", model="90902 single settle")
    ET.SubElement(root, "option", timestep=".001", integrator="implicitfast", solver="Newton",
                  iterations="50", cone="elliptic", impratio="5", gravity="0 0 -9.81")
    a = ET.SubElement(root, "asset")
    w = ET.SubElement(root, "worldbody")
    S.add_rack(w, dest)
    from build import ROOT
    for suffix, path in [("_skin", p["visual"])] + [("_h%d" % j, h) for j, h in enumerate(p["collision"])]:
        ET.SubElement(a, "mesh", name="scanned" + suffix, file=str(ROOT / path), inertia="shell")
    S.add_trim(w, {"pos": [0, 0, 0], "quat": [1, 0, 0, 0]}, p, "scanned")
    model = _mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    return model, dest["slots"][slot_index], p


slot_ids = [s['id'] for s in scene['racks'][1]['slots']]
idx = slot_ids.index(args.slot)
model, s, part = (compile_slot_part if args.part != 'part1' else S.compile_slot)(scene, idx)
v = S.body_cloud(model, model.body('scanned').id)
base = S.origin(s)
S.set_profile(model, 'stick')
if args.settle_s is not None:
    S.SETTLE_S = float(args.settle_s)
out = dict(slot=args.slot, profile='stick', part=args.part, scope='physics, free %s only, no hand; settle-study harness' % args.part,
           cases=[])
for tname, ang in ((k, TILTS[k]) for k in args.tilts.split(',')) if args.tilts else ((k, TILTS[k]) for k in DEFAULT_TILTS):
    for X in XS:
        rows = []
        for seed in [None] + SEEDS:
            pose = base + S.placed(S.quat(ang), v, offsetmm=X, side_mm=0, zoffmm=2)
            jit = None
            if seed is not None:
                rng = np.random.default_rng(seed)
                jit = (rng.uniform(-.002, .002), rng.uniform(-.002, .002), rng.uniform(-.5, .5))
                pose[0] += jit[0]
                pose[1] += jit[1]
                delta = np.zeros(4)
                mj.mju_axisAngle2Quat(delta, np.array([0., 0., 1.]), np.deg2rad(jit[2]))
                q_out = np.zeros(4)
                mj.mju_mulQuat(q_out, delta, pose[3:7].copy())
                pose[3:7] = q_out
            res = S.simulate(model, s, v, pose, 'stick')
            if 'final_pose_m_wxyz' not in res:
                rows.append(dict(seed=seed, feed_contact=True, feed_time_s=res.get('feed_contact_time_s')))
                continue
            fin = np.asarray(res['final_pose_m_wxyz'], float)
            Rf = S.mat(fin[3:])
            pad_x, zmin = trailing_pad_x(v, fin[:3] - base[:3], Rf)
            elev = float(np.degrees(np.arcsin(np.clip(Rf[2, 0], -1, 1))))      # long axis (CAD x) elevation
            R0 = S.mat(pose[3:7])
            rot = float(np.degrees(np.arccos(np.clip((np.trace(R0.T @ Rf) - 1) / 2, -1, 1))))
            rows.append(dict(seed=seed, final_pose_m_wxyz=[round(float(x), 6) for x in fin], jitter=None if jit is None else dict(dx_mm=round(jit[0] * 1e3, 3), dy_mm=round(jit[1] * 1e3, 3), dyaw_deg=round(jit[2], 3)),
                             trailing_pad_x_mm=round(1e3 * pad_x, 2), lowest_over_floor_mm=round(1e3 * zmin, 2),
                             long_axis_elev_deg=round(elev, 2), rotation_from_release_deg=round(rot, 2),
                             stable=res['stable'], inside=res['inside'], span_mm=round(res['final_half_second_span_mm'], 3),
                             angle_deg=round(res['final_half_second_angle_deg'], 3), lean_side=res['lean_side'],
                             partner_free_width_mm=res['partner_free_width_mm'], partner_half_clear=res['partner_half_clear'],
                             warnings=res['warnings'], contacts=res['contact_geoms_final'][:6],
                             both_pads_over_floor=bool(pad_x * 1e3 >= PAD_OVER_MM and zmin * 1e3 <= 3.0)))
        ok = [r for r in rows if 'trailing_pad_x_mm' in r]
        out['cases'].append(dict(tilt=tname, trailing_end_x_mm=X, runs=rows,
                                 n_runs=len(ok), n_distinct_final=cluster_count(ok) if ok else 0,
                                 all_stable=all(r['stable'] for r in ok) if ok else None,
                                 pad_over_floor_all=all(r['trailing_pad_x_mm'] >= PAD_OVER_MM for r in ok) if ok else None))
        print(tname, X, [(r.get('trailing_pad_x_mm'), r.get('long_axis_elev_deg'), r.get('stable')) for r in rows], flush=True)
Path(args.out).mkdir(parents=True, exist_ok=True)
(Path(args.out) / 'release_map.json').write_text(json.dumps(out, indent=1, default=float))
print('done', flush=True)
