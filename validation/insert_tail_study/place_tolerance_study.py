"""Placement base-offset tolerance study (planner only; development; not an evaluation; no window change made).

Question (NOTES 39av): over which base offsets (lateral, forward, yaw) from the destination dock pose does the right-arm
insert plan for D01 stay feasible, with the planner's own clearances and plan checks unchanged?

Planner inputs are the carry's placement inputs: transfer_place.plan_insert (carry.py:977) with the PLACE_SETTINGS and the
MEASURED_FINGERS flag used by the 39at dock runs. The base of each cell is built as insert_bench.base_pose_offset (lateral =
base y, forward = pelvis +x, yaw about base z); zero offset is insert_bench.DOCK_BASE. The joint posture and the in-hand
pose are held fixed across cells (the planner starts from them); only the base changes.

Anchors (in-hand pose, planner input):
  E  the in-hand estimate recorded at the gate pass of run hh-r2 (exported in place_tolerance_inputs.json);
  N  the library nominal, inv(T_part_hand) (the feasibility-filter convention).
Perturbations (estimator-sized, wrist frame, fixed set): translation 1.5 mm along each axis, rotation 0.4 deg about each axis,
  6 cases plus the unperturbed pose. A cell is feasible only if all 7 plans pass.

Stage 1 (gate): origin (zero offset) for each anchor. If no anchor's origin is feasible under all 7 cases, the grid is not run.
Stage 2 (grid, only if stage 1 passes for an anchor): one-at-a-time lateral (21), forward (9), yaw (7), plus a lateral x yaw
  slice at forward 0 (21 x 7) and a lateral x forward slice at yaw 0. Each cell is refused or feasible with the planner's
  failure text and the planner.report minima (clearances, joint-limit margins, torque ratio).

Usage: place_tolerance_study.py OUT.jsonl [--stage gate|grid] [--anchor E|N]
Env: TRIM_ROOT (frozen release), TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB are not needed (candidate and posture come from inputs).
"""
import argparse, json, os, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
os.environ.setdefault('TRIM_PLACE_MEASURED_FINGERS', '1')      # as in the 39at dock runs (env of dl-s9601); flags recorded in the output
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from trimstack import insert_bench as ib
from trimstack import transfer_place as tp
from trimstack.insert_plan import InsertPlanner
from trimstack.motion import Unreachable

INPUTS = HERE / 'place_tolerance_inputs.json'
LAT_GRID = [round(-0.20 + 0.02 * k, 2) for k in range(21)]
FWD_GRID = [round(-0.10 + 0.025 * k, 3) for k in range(9)]
YAW_GRID = [-6., -4., -2., 0., 2., 4., 6.]
PERT_T_MM = 1.5
PERT_R_DEG = 0.4


def load_inputs(path=INPUTS):
    d = json.loads(Path(path).read_text())
    cand = d['candidate']
    return dict(base=np.asarray(d['base'], float), plan_joints=np.asarray(d['plan_joints'], float),
                order=np.asarray(d['order'], int), candidate=cand, T_E=np.asarray(d['T_wrist_part'], float),
                T_N=np.linalg.inv(np.asarray(d['T_part_hand'], float)))


def base_offset(lat, fwd, yaw_deg):
    """Base 7-vector: lateral (base y, m), forward (pelvis +x, m), yaw (deg about base z). Zero offset is DOCK_BASE."""
    return ib.base_pose_offset(float(lat), float(yaw_deg), dr_m=-float(fwd))


def perturbations(T):
    """Unperturbed pose and the 6 estimator-sized perturbations of the wrist-frame part pose (translation, rotation)."""
    out = [('nominal', T)]
    for k, ax in enumerate('xyz'):
        e = np.zeros(3); e[k] = 1.0
        Tt = T.copy(); Tt[:3, 3] += PERT_T_MM * 1e-3 * e
        out.append(('t%s+%.1fmm' % (ax, PERT_T_MM), Tt))
        Tr = T.copy(); Tr[:3, :3] = Rot.from_rotvec(np.radians(PERT_R_DEG) * e).as_matrix() @ T[:3, :3]
        out.append(('r%s+%.1fdeg' % (ax, PERT_R_DEG), Tr))
    return out


def plan_cell(inp, base, T):
    """The carry's placement plan (transfer_place.plan_insert with the same settings), keeping the planner report on refusal.
    Any exception is a refusal, as the carry treats it (carry.py:981)."""
    rec = dict(feasible=False, reason=None, segments=None, minima={}, report_failure=None)
    planner = None
    try:
        planner = InsertPlanner(ib.ROOT, 'D01', base, torso_align=np.array([-0.2, 0., 0.]),
                                torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')
        planner.arm.ik_restart = tp.IK_RESTART
        planner.clear_fingers = inp['plan_joints'][-7:].copy() if tp.MEASURED_FINGERS else None
        q_hold = np.zeros(50)
        q_hold[7:50] = inp['plan_joints']
        segs = planner.plan(q_hold, np.asarray(T, float), inp['candidate'], **tp.PLACE_SETTINGS)
        rec.update(feasible=True, segments=segs)
    except Exception as exc:
        rec.update(feasible=False, reason='%s: %s' % (type(exc).__name__, str(exc)[:200]))
    if planner is not None:
        rep = dict(planner.report)
        rec['report_failure'] = rep.get('failure')
        # minima: top-level keys exist only after a full pass; on refusal the per-stage rows (rep['stages']) carry them
        top = {k: v for k, v in rep.items() if isinstance(v, (int, float)) and any(t in k for t in ('min', 'margin', 'clear', 'ratio'))}
        stages = [{k: v for k, v in st.items() if isinstance(v, (int, float, str, type(None)))} for st in (rep.get('stages') or [])
                  if isinstance(st, dict)]
        rec['minima'] = dict(top=top, stages=stages)
    return rec


def feasible_all(inp, base, T_anchor):
    """All perturbation cases for one base. Returns (all_ok, per-case list without segment arrays)."""
    rows = []
    for name, T in perturbations(T_anchor):
        r = plan_cell(inp, base, T)
        rows.append(dict(case=name, feasible=r['feasible'], reason=r['reason'], minima=r['minima'],
                         report_failure=r['report_failure']))
    return all(r['feasible'] for r in rows), rows


def cells():
    """Grid cells as (kind, lateral, forward, yaw): one-at-a-time sweeps, lateral x yaw at forward 0, lateral x forward at yaw 0."""
    for lat in LAT_GRID:
        yield ('lat', lat, 0., 0.)
    for fwd in FWD_GRID:
        yield ('fwd', 0., fwd, 0.)
    for yaw in YAW_GRID:
        yield ('yaw', 0., 0., yaw)
    for lat in LAT_GRID:
        for yaw in YAW_GRID:
            yield ('latyaw', lat, 0., yaw)
    for lat in LAT_GRID:
        for fwd in FWD_GRID:
            yield ('latfwd', lat, fwd, 0.)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--stage', choices=['gate', 'grid'], default='gate')
    ap.add_argument('--anchor', choices=['E', 'N'], default=None)
    a = ap.parse_args(argv)
    if a.out.exists():
        sys.exit('choose a new output file')
    inp = load_inputs()
    anchors = [a.anchor] if a.anchor else ['E', 'N']
    T_of = dict(E=inp['T_E'], N=inp['T_N'])
    log = open(a.out, 'w')
    log.write(json.dumps(dict(stage='flags', MEASURED_FINGERS=tp.MEASURED_FINGERS, IK_RESTART=tp.IK_RESTART,
                              WAIST_SEARCH=tp.WAIST_SEARCH, NUDGE_SEARCH=tp.NUDGE_SEARCH, STAGED_SEARCH=tp.STAGED_SEARCH)) + '\n')
    origin_ok = {}
    for an in anchors:
        t0 = time.time()
        ok, rows = feasible_all(inp, ib.DOCK_BASE, T_of[an])
        origin_ok[an] = ok
        log.write(json.dumps(dict(stage='gate_origin', anchor=an, feasible_all=ok, rows=rows, secs=round(time.time() - t0, 1))) + '\n')
        log.flush()
    if a.stage == 'grid':
        for an in [k for k in anchors if origin_ok.get(k)]:
            for kind, lat, fwd, yaw in cells():
                base = base_offset(lat, fwd, yaw)
                ok, rows = feasible_all(inp, base, T_of[an])
                log.write(json.dumps(dict(stage='grid', anchor=an, kind=kind, lat=lat, fwd=fwd, yaw=yaw, feasible_all=ok,
                                          rows=rows)) + '\n')
                log.flush()
    log.close()
    print('origin feasible (all 7 cases):', origin_ok, flush=True)


if __name__ == '__main__':
    main()
