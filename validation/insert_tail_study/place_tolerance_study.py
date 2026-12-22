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

NOTES 39az additions: --profile selects the planner configuration BEFORE trimstack is imported (its flags are read at import).
  study        the 39av-39ax configuration, kept for the record (MEASURED_FINGERS on, plain planner, release flags off);
  engine       the engine's environment defaults (carry._place_begin -> transfer_place.plan_insert; MEASURED_FINGERS off);
  engine-staged  engine plus TRIM_PLACE_STAGED_SEARCH=1 (the search of the placed-d347 engine record; wall-clock budget);
  bench-ms     the bench milestone (insert_bench.py:1600-1611): five release flags on, squeeze 0, hold_fingers, closed_from_hold.
  Every profile sets every planner flag explicitly, so no flag leaks in from the shell. The flags line records them.

NOTES 39bc: --cells-json runs the grid stage on an explicit cell list for one anchor and bypasses the origin gate (the origin
  is still computed and logged as a control). Usage: place_tolerance_study.py OUT.jsonl [--profile P] [--stage gate|grid] [--anchor E|F|N] [--release-robust]
Env: TRIM_ROOT (frozen release), TRIM_HOLD_RUN and TRIM_CANDIDATE_LIB are not needed (candidate and posture come from inputs).
"""
import argparse, json, os, re, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
_OFF = {'TRIM_PLACE_STAGED_SEARCH': '0', 'TRIM_PLACE_NUDGE_SEARCH': '0', 'TRIM_PLACE_WAIST_SEARCH': '0',
        'TRIM_PLACE_IK_RESTART': '0', 'TRIM_PLACE_LEFT_HOLD': '0', 'TRIM_PLACE_MEASURED_BASE': '0',
        'TRIM_PLACE_SUPPORTED_RELEASE': '0', 'TRIM_RELEASE_SWEPT': '0', 'TRIM_RELEASE_START_DEPTH': '0',
        'TRIM_RETRACT_REVERSED': '0', 'TRIM_SETDOWN_PRELOAD': '0', 'TRIM_RELEASE_ROBUST': '0',
        'TRIM_PLACE_MEASURED_FINGERS': '0', 'TRIM_PLACE_REACH_PAIR_ORDER': '0', 'TRIM_SETDOWN_MARGIN_GATE': '0',
        'TRIM_PLACE_LEVEL_GATE': '0', 'TRIM_PLACE_TILT_GATE': '0', 'TRIM_PLACE_SONIC_REF': '0', 'TRIM_ARM_VEL_REF': '0',
        'TRIM_PLACE_IK_LOG': '0'}
_BENCH_RELEASE = {'TRIM_PLACE_SUPPORTED_RELEASE': '1', 'TRIM_RELEASE_SWEPT': '1', 'TRIM_RELEASE_START_DEPTH': '1',
                  'TRIM_SETDOWN_PRELOAD': '1', 'TRIM_RETRACT_REVERSED': '1'}
PROFILES = {
    'study': dict(_OFF, TRIM_PLACE_MEASURED_FINGERS='1'),
    'engine': dict(_OFF),
    'engine-staged': dict(_OFF, TRIM_PLACE_STAGED_SEARCH='1'),
    'bench-ms': dict(_OFF, **_BENCH_RELEASE),
}


def _profile_from_argv(argv):
    for i, a in enumerate(argv):
        if a == '--profile' and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith('--profile='):
            return a.split('=', 1)[1]
    return 'study'


PROFILE = _profile_from_argv(sys.argv[1:])
if PROFILE not in PROFILES:
    sys.exit('unknown --profile %r (choose %s)' % (PROFILE, ', '.join(sorted(PROFILES))))
os.environ.update(PROFILES[PROFILE])      # read at import of trimstack (insert_plan, transfer_place)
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


def base_offset_from(b0, lat, fwd, yaw_deg):
    """As base_offset, but from base b0 (7-vector) instead of DOCK_BASE (NOTES 39bc: the truth ceiling uses its own run base).
    Same formula as insert_bench.base_pose_offset: lateral adds to y, forward adds to x, yaw rotates the orientation about z."""
    from scipy.spatial.transform import Rotation as _R
    b = np.asarray(b0, float)
    p = b[:3] + np.array([0., float(lat), 0.])
    p[0] += float(fwd)
    x, y, z, w = (_R.from_euler('ZYX', [float(yaw_deg), 0., 0.], degrees=True) * _R.from_quat([b[4], b[5], b[6], b[3]])).as_quat()
    return np.array([p[0], p[1], p[2], w, x, y, z])


def classify_refusal(text):
    """Coarse class of a planner refusal text (NOTES 39bc). The exception prefix (e.g. 'Unreachable: ') is stripped first.
    'time_budget' is a planner time or evaluation budget refusal, kept apart from geometric classes; 'none' for a feasible plan."""
    if text is None:
        return 'none'
    t = re.sub(r'^\w+: ', '', text.strip()).lower()
    if re.search(r'\bbudget\b|\bwall\b|timeout|time limit', t):
        return 'time_budget'
    if 'no straight retreat' in t or 'release robust' in t:
        return 'release_robust'
    if 'start-depth' in t or 'start depth' in t:
        return 'start_depth'
    if re.search(r'\brack\b.*\bpenetrat|\bpart-rack\b|\bhand-rack\b', t):
        return 'rack_or_self'
    if re.search(r'penetrat|released part', t):
        return 'release_penetration'
    if re.search(r'\brack\b|self collision|self-collision', t):
        return 'rack_or_self'
    if re.search(r'wrist ik|\bik\b|joint limit|\breach\b', t):
        return 'ik_reach'
    if re.search(r'\bwalk\b', t):
        return 'walk'
    return 'other'


def load_cells(path):
    """A cell list written before the run (NOTES 39bc): JSON list of [kind, lat, fwd, yaw]."""
    rows = json.loads(Path(path).read_text())
    return [(str(k), float(a), float(b), float(c)) for k, a, b, c in rows]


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


_RE_LIMIT = re.compile(r'distance (-?\d+\.\d+) mm against its limit (-?\d+\.\d+) mm')
_RE_PEN = re.compile(r'penetrates\b.*?\bby (\d+\.\d+) mm')
_RE_SIGNED = re.compile(r'part penetration (-?\d+\.\d+) mm')   # insert_plan.py release posture: signed value


def parse_margin(text, start_depth=False):
    """Margin (mm) of a refusal from the planner's own text: distance minus the body's own limit when the text states both
    ("distance -2.51 mm against its limit -1.22 mm" gives -1.29), else minus the penetration when it states one (zero
    limit). None when the text states neither (the refusal is then reported by its text only). NOTES 39az."""
    t = text or ''
    m = _RE_LIMIT.search(t)
    if m:
        return float(m.group(1)) - float(m.group(2))
    m = _RE_SIGNED.search(t)
    if m:
        # the release posture print is the raw depth; with the start-depth rule the limit is not in the text, so no margin
        return None if start_depth else float(m.group(1))
    m = _RE_PEN.search(t)
    if m:
        return -float(m.group(1))
    return None


def plan_cell(inp, base, T, settings=None):
    """The carry's placement plan (transfer_place.plan_insert with the same settings), keeping the planner report on refusal.
    Any exception is a refusal, as the carry treats it (carry.py:981)."""
    rec = dict(feasible=False, reason=None, segments=None, minima={}, report_failure=None, margin_mm=None)
    planner = None
    try:
        planner = InsertPlanner(ib.ROOT, 'D01', base, torso_align=np.array([-0.2, 0., 0.]),
                                torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')
        planner.arm.ik_restart = tp.IK_RESTART
        planner.clear_fingers = inp['plan_joints'][-7:].copy() if tp.MEASURED_FINGERS else None
        q_hold = np.zeros(50)
        q_hold[7:50] = inp['plan_joints']
        kw = SETTINGS if settings is None else settings
        T_wp = np.asarray(T, float)
        # the same dispatch as transfer_place.plan_insert (engine) and insert_bench.plan_variant (bench milestone)
        if PROFILE == 'bench-ms':
            planner.clear_fingers = None      # the bench milestone does not set the measured-finger check
            segs = planner.plan(q_hold, T_wp, inp['candidate'], hold_fingers=np.asarray(q_hold[43:50], float),
                                closed_from_hold=True, **dict(kw, squeeze=0.0))
        elif tp.STAGED_SEARCH:
            segs = planner.plan_staged_search(q_hold, T_wp, inp['candidate'], **kw)
        else:
            segs = planner.plan(q_hold, T_wp, inp['candidate'], **kw)
        rec.update(feasible=True, segments=segs, release_robust=(planner.report.get('release_robust')))
    except Exception as exc:
        rec.update(feasible=False, reason='%s: %s' % (type(exc).__name__, str(exc)))   # full text (NOTES 39ax)
        from trimstack import insert_plan as _ip
        rec['margin_mm'] = parse_margin(rec['reason'], start_depth=bool(_ip.RELEASE_START_DEPTH))
    if planner is not None:
        rep = dict(planner.report)
        rec['report_failure'] = rep.get('failure')
        rec['retract_reversed'] = rep.get('retract_reversed')      # u and end slack of the reversed retract (NOTES 39az)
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
        rows.append(dict(case=name, feasible=r['feasible'], reason=r['reason'], margin_mm=r['margin_mm'], minima=r['minima'],
                         report_failure=r['report_failure'], retract_reversed=r.get('retract_reversed'),
                         refusal_class=classify_refusal(r['reason'])))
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


def flags_record():
    """Every planner flag that reaches a plan (read from the modules, after the profile env is set), for the output flags line."""
    from trimstack import insert_plan as ip
    return dict(MEASURED_FINGERS=tp.MEASURED_FINGERS, MEASURED_BASE=tp.MEASURED_BASE, LEFT_HOLD=tp.LEFT_HOLD,
                IK_RESTART=tp.IK_RESTART, WAIST_SEARCH=tp.WAIST_SEARCH, NUDGE_SEARCH=tp.NUDGE_SEARCH,
                STAGED_SEARCH=tp.STAGED_SEARCH, SUPPORTED_RELEASE=ip.SUPPORTED_RELEASE, RELEASE_SWEPT=ip.RELEASE_SWEPT,
                RELEASE_START_DEPTH=ip.RELEASE_START_DEPTH, RETRACT_REVERSED=ip.RETRACT_REVERSED,
                SETDOWN_PRELOAD=ip.SETDOWN_PRELOAD_ON, RELEASE_ROBUST=ip.RELEASE_ROBUST,
                REACH_PAIR_ORDER=ip.REACH_PAIR_ORDER, SETDOWN_MARGIN_GATE=ip.SETDOWN_MARGIN_GATE,
                squeeze=(0.0 if PROFILE == 'bench-ms' else float(SETTINGS.get('squeeze', 0.))), hold_fingers_used=PROFILE == 'bench-ms',
                closed_from_hold=PROFILE == 'bench-ms', search=('staged' if tp.STAGED_SEARCH else 'plain'),
                base_source='DOCK_BASE (origin) or the anchor case base')


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--profile', default='study', choices=sorted(PROFILES),
                    help='planner configuration (NOTES 39az); default study = the 39av-39ax record')
    ap.add_argument('--stage', choices=['gate', 'grid'], default='gate')
    ap.add_argument('--anchor', choices=['E', 'F', 'N', 'T', 'A12'], default=None,
                    help='default: E, F and N; T = seed-9312 truth control (evaluation only, clause b); '
                         'A12 = amendment-12 fused policy estimate (primary case, NOTES 39ax)')
    ap.add_argument('--release-robust', action='store_true', help='NOTES 39aw: robust straight retract (default off)')
    ap.add_argument('--cells-json', type=Path, default=None,
                    help='NOTES 39bc: grid stage runs exactly these [kind, lat, fwd, yaw] cells (list written before the run)')
    a = ap.parse_args(argv)
    if a.cells_json and (a.stage != 'grid' or not a.anchor):
        ap.error('--cells-json needs --stage grid and one --anchor')
    if a.out.exists():
        sys.exit('choose a new output file')
    cells_list = load_cells(a.cells_json) if a.cells_json else None   # read once, before the output is opened (NOTES 39bc review)
    if cells_list is not None and not cells_list:
        sys.exit('--cells-json is empty')
    if a.profile != PROFILE:
        sys.exit('profile is fixed at import (sys.argv); got %r, process has %r' % (a.profile, PROFILE))
    if a.release_robust:
        if PROFILE == 'bench-ms':
            sys.exit('--release-robust is refused with bench-ms (insert_plan refuses it with SUPPORTED_RELEASE)')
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
    log.write(json.dumps(dict(stage='flags', profile=PROFILE, **flags_record(), settings=SETTINGS,
                              cells_json=str(a.cells_json) if a.cells_json else None,
                              cells=cells_list)) + '\n')
    origin_ok = {}
    for an in anchors:
        t0 = time.time()
        ok, rows = feasible_all(inp_of[an], base_of[an], T_of[an])
        origin_ok[an] = ok
        log.write(json.dumps(dict(stage='gate_origin', anchor=an, feasible_all=ok, rows=rows, secs=round(time.time() - t0, 1))) + '\n')
        log.flush()
    if a.stage == 'grid':
        grid_cells = cells_list if cells_list is not None else list(cells())
        for an in [k for k in anchors if origin_ok.get(k) or a.cells_json]:
            for kind, lat, fwd, yaw in grid_cells:
                base = base_offset_from(base_of[an], lat, fwd, yaw)
                ok, rows = feasible_all(inp_of[an], base, T_of[an])
                log.write(json.dumps(dict(stage='grid', anchor=an, kind=kind, lat=lat, fwd=fwd, yaw=yaw, base=[round(float(v), 6) for v in base], feasible_all=ok,
                                          rows=rows)) + '\n')
                log.flush()
    log.close()
    print('origin feasible (all 7 cases):', origin_ok, flush=True)


if __name__ == '__main__':
    main()
