"""Free-settle drops (development): set the part pose, remove the hand (no hand contacts), let the part settle on the
rack, then score with place_eval. Two case sets: --cases-json (pose list) or --map (perturbed planned release pose).

Part pose is in bench frame (origin = slot centre); place_eval receives world = bench + slot centre.
PLANNING: the map is built from the release-map planned rest pose (rest_end) and mesh; no sim truth is used to build cases.
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot

ap = argparse.ArgumentParser()
ap.add_argument('--pinch', type=Path, required=True)
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--label', required=True)
src = ap.add_mutually_exclusive_group(required=True)
src.add_argument('--cases-json', type=Path, default=None, help='JSON list of {name, pos_bench_m[3], quat_wxyz[4]}')
src.add_argument('--map', action='store_true', help='perturbed planned release pose map (roll, y, depth)')
ap.add_argument('--settle-s', type=float, default=3.0)
a = ap.parse_args()
if a.out.exists():
    raise SystemExit('out dir exists, refusing to overwrite: %s' % a.out)

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))   # repo root (trimstack)
from trimstack.grasp_bench import Bench
from trimstack.job import ROOT
from trimstack import place_eval

pinch = json.loads(a.pinch.read_text())
rest0 = np.asarray(pinch['rest_world_m_wxyz'], float)
centre = np.asarray(pinch['slot_centre_m'], float)
b = Bench(ROOT, 'part1', spec={'source_slot': 'D01', 'rack_index': 1, 'quat_wxyz': rest0[3:7].tolist(), 'rack_full': True})
m, d = b.m, b.d
hand_geoms = np.where((b.groups >= 1) & (b.groups <= 4))[0]
m.geom_contype[hand_geoms] = 0          # hand removed: no hand contacts (model edit for this script only)
m.geom_conaffinity[hand_geoms] = 0
pr_geoms = np.where((b.groups == 0) | (b.groups == 5))[0]
m.geom_margin[pr_geoms] = 0.001   # local to this script: contacts reported within 1 mm, so the start gap is measured
m.geom_gap[pr_geoms] = 0.0        # no force until actual penetration
scene_slot = json.loads((ROOT / 'scene.json').read_text())['racks'][1]['slots']
slot = next(s_ for s_ in scene_slot if s_['id'] == 'D01')

if a.map:
    rel = json.loads((Path(__file__).resolve().parents[2] / 'validation/insert_tail_study/release_map_rest_poses.json').read_text())
    re = np.asarray(next(r['final_pose_m_wxyz'] for c in rel['cases'] if c['trailing_end_x_mm'] == -20.0 for r in c['runs'][:1]), float)
    base_pos = re[:3] - centre
    base_R = Rot.from_quat([re[4], re[5], re[6], re[3]])
    cases = [dict(name='base', pos_bench_m=base_pos.tolist(), R=base_R)]
    for dr in (-8, -4, -2, -1, 1, 2, 4, 8):
        cases.append(dict(name=f'roll{dr:+d}', pos_bench_m=base_pos.tolist(), R=Rot.from_euler('x', dr, degrees=True) * base_R))
    for dy in (-4, -2, -1, 1, 2, 4):
        cases.append(dict(name=f'y{dy:+d}mm', pos_bench_m=(base_pos + [0, dy * 1e-3, 0]).tolist(), R=base_R))
    for dx in (-4, -2, 2, 4):
        cases.append(dict(name=f'depth{dx:+d}mm', pos_bench_m=(base_pos + [dx * 1e-3, 0, 0]).tolist(), R=base_R))
else:
    cases = []
    for c in json.loads(a.cases_json.read_text()):
        cases.append(dict(name=c['name'], pos_bench_m=c['pos_bench_m'], R=Rot.from_quat([c['quat_wxyz'][1], c['quat_wxyz'][2], c['quat_wxyz'][3], c['quat_wxyz'][0]])))

dt = m.opt.timestep
out = []
for c in cases:
    mj.mj_resetData(m, d)
    q = c['R'].as_quat()
    d.qpos[-7:] = np.r_[c['pos_bench_m'], q[3], q[0], q[1], q[2]]
    mj.mj_forward(m, d)
    part_g = set(np.where(b.groups == 5)[0].tolist()); rack_g = set(np.where(b.groups == 0)[0].tolist())
    def _min_dist():
        ds = [float(d.contact[i].dist) for i in range(d.ncon) if (int(d.contact[i].geom1) in part_g and int(d.contact[i].geom2) in rack_g) or (int(d.contact[i].geom2) in part_g and int(d.contact[i].geom1) in rack_g)]
        return min(ds) if ds else None
    _md = _min_dist(); lift_mm = 0.0
    if _md is not None and _md < 0.0006:                 # overlapping or touching start: drop it from higher (a drop, not a teleport into the rack)
        lift_mm = round(1e3 * (0.0006 - _md) + 0.0, 3)
        d.qpos[-7 + 2] += lift_mm * 1e-3
        mj.mj_forward(m, d)
    start_min_dist_mm = round(1e3 * _min_dist(), 3) if _min_dist() is not None else None   # after any lift; negative = overlap
    ts, qs = [], []
    n = int(round(a.settle_s / dt))
    for i in range(n):
        mj.mj_step(m, d)
        if i % max(1, int(round(0.01 / dt))) == 0:
            ts.append(i * dt); qs.append(d.qpos[-7:].copy())
    world = np.asarray(qs, float).copy(); world[:, :3] += centre
    pe = place_eval.score(b.verts, np.asarray(ts), world, slot, slots=scene_slot, robot_touching=False, warnings=0)
    fin = world[-1]
    out.append(dict(name=c['name'], start_pos_bench_m=c['pos_bench_m'], start_lift_mm=lift_mm, start_min_part_rack_dist_mm=start_min_dist_mm, final_world_quat=np.round(fin[3:7], 5).tolist(),
                    final_bench_mm=np.round(1e3 * (fin[:3] - centre), 2).tolist(),
                    place_eval={k: pe.get(k) for k in ['inside', 'stable', 'mouth_setback_mm', 'orientation_error_deg', 'partner_free_width_mm', 'failed']}))
    print(c['name'], out[-1]['place_eval'], flush=True)
a.out.mkdir(parents=True)
(a.out / (a.label + '.json')).write_text(json.dumps(dict(label=a.label, hand_removed=True, settle_s=a.settle_s, cases=out), indent=1, default=float))
