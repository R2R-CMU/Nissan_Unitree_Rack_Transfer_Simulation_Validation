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

NOTES 39aw additions: anchor F (the align-hold fused estimate of seed 9312, from estimator_study_align_20261221.json, K=3 ending
  at 7.651 s, first accepted draw per instant; the E plan posture is kept); --release-robust turns on the robust retract
  (insert_plan.RELEASE_ROBUST search, planner only; default off, the 39av construction is unchanged without it).

Usage: place_tolerance_study.py OUT.jsonl [--stage gate|grid] [--anchor E|F|N] [--release-robust]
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
ALIGN_RECORDS = HERE / 'estimator_study_align_20261221.json'
ALIGN_INSTANTS = ('align_hold t=7.451', 'align_hold t=7.551', 'align_hold t=7.651')
SETTINGS = dict(tp.PLACE_SETTINGS)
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


def fused_align_estimate(path=ALIGN_RECORDS, labels=ALIGN_INSTANTS):
    """Fused in-hand estimate (NOTES 39aw, anchor F): for each align-hold instant the first accepted draw (file order) gives
    its wrist-frame part pose (first pass, else second pass); the poses are fused by mean translation and chordal mean
    rotation. Policy-side estimates only (no truth fields are read)."""
    from scipy.spatial.transform import Rotation as _R
    recs = json.loads(Path(path).read_text())['records']
    Ts = []
    for lab in labels:
        cand = None
        for r in recs:
            if r.get('label') != lab:
                continue
            if r.get('ok') and r.get('T'):
                cand = np.asarray(r['T'], float); break
            p2 = r.get('pass2')
            if isinstance(p2, dict) and p2.get('ok') and p2.get('T'):
                cand = np.asarray(p2['T'], float); break
        if cand is None:
            raise ValueError('no accepted draw at %s' % lab)
        Ts.append(cand)
    T = np.eye(4)
    T[:3, 3] = np.mean([x[:3, 3] for x in Ts], axis=0)
    T[:3, :3] = _R.from_matrix([x[:3, :3] for x in Ts]).mean().as_matrix()
    return T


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


TRUTH_CONTROL = HERE / 'truth_control_9312_hold_end.json'


def load_truth_control(path=TRUTH_CONTROL):
    """NOTES 39ax, clause (b): seed-9312 hold-end truth (EVALUATION ONLY, never a policy input): the hold posture, the
    recorded truth wrist-to-part transform, and the bench base of the fused run. Returns (inp-like dict, base)."""
    d = json.loads(Path(path).read_text())
    q = np.asarray(d['q_hold'], float)
    return dict(plan_joints=q[7:50].copy(), T=np.asarray(d['T_wrist_part_truth'], float)), np.asarray(d['plan_base_used'], float)


AMEND12_CASE = HERE / 'amend12_fused_policy_hold_end.json'


def load_amend12_case(path=AMEND12_CASE):
    """NOTES 39ax primary case: the amendment-12 fused POLICY estimate (no truth) at the seed-9312 hold posture (the hold
    posture is taken from the truth-control file, which is the same hold store) and the run's bench base."""
    d = json.loads(Path(path).read_text())
    q = np.asarray(json.loads(TRUTH_CONTROL.read_text())['q_hold'], float)
    return dict(plan_joints=q[7:50].copy(), T=np.asarray(d['T_wrist_part_policy'], float)), np.asarray(d['plan_base_used'], float)


def plan_cell(inp, base, T, settings=None):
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
        segs = planner.plan(q_hold, np.asarray(T, float), inp['candidate'], **(SETTINGS if settings is None else settings))
        rec.update(feasible=True, segments=segs, release_robust=(planner.report.get('release_robust')))
    except Exception as exc:
        rec.update(feasible=False, reason='%s: %s' % (type(exc).__name__, str(exc)))   # full text (NOTES 39ax)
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
    ap.add_argument('--anchor', choices=['E', 'F', 'N', 'T', 'A12'], default=None,
                    help='default: E, F and N; T = seed-9312 truth control (evaluation only, clause b); '
                         'A12 = amendment-12 fused policy estimate (primary case, NOTES 39ax)')
    ap.add_argument('--release-robust', action='store_true', help='NOTES 39aw: robust straight retract (default off)')
    a = ap.parse_args(argv)
    if a.out.exists():
        sys.exit('choose a new output file')
    if a.release_robust:
        SETTINGS['release_robust'] = True
    inp = load_inputs()
    anchors = [a.anchor] if a.anchor else ['E', 'F', 'N']
    T_of = dict(E=inp['T_E'], N=inp['T_N'], F=fused_align_estimate())
    inp_of = {k: inp for k in 'EFN'}
    base_of = {k: ib.DOCK_BASE for k in 'EFN'}
    if a.anchor == 'T':
        # clause (b): the truth control at the seed-9312 hold posture and the fused run's bench base (evaluation only)
        ctrl, ctrl_base = load_truth_control()
        inp_of['T'] = dict(inp, plan_joints=ctrl['plan_joints'])
        base_of['T'] = ctrl_base
        T_of['T'] = ctrl['T']
        anchors = ['T']
    if a.anchor == 'A12':
        # NOTES 39ax primary case: the amendment-12 fused policy estimate at the seed-9312 hold posture and the run's base
        case, case_base = load_amend12_case()
        inp_of['A12'] = dict(inp, plan_joints=case['plan_joints'])
        base_of['A12'] = case_base
        T_of['A12'] = case['T']
        anchors = ['A12']
    log = open(a.out, 'w')
    log.write(json.dumps(dict(stage='flags', MEASURED_FINGERS=tp.MEASURED_FINGERS, IK_RESTART=tp.IK_RESTART,
                              WAIST_SEARCH=tp.WAIST_SEARCH, NUDGE_SEARCH=tp.NUDGE_SEARCH, STAGED_SEARCH=tp.STAGED_SEARCH,
                              settings=SETTINGS)) + '\n')
    origin_ok = {}
    for an in anchors:
        t0 = time.time()
        ok, rows = feasible_all(inp_of[an], base_of[an], T_of[an])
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
