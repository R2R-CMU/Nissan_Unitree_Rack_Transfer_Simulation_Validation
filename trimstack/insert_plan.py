"""Destination insertion planner for a short trim (part1) into a D-slot opening. Simulation only.

Inputs are policy-legal: nominal design data (scene.json, CAD, reach.json), the robot model
(approach.xml, which already contains the source and destination racks), the robot's own joint
encoders at the end of the source pick, and estimates supplied by the caller (dock base pose,
in-hand transform, opening offsets). The planner never reads simulator ground truth.
Distances to racks and robot are queried only to check the planned path before it is commanded.

Geometry (Amendment 10, source orientation): the part's CAD long axis runs along world +x, with
the CAD y axis up (quat wxyz (0.7071, 0.7071, 0, 0), i.e. +90 degrees about x). The gripped end
is the -x end (the hand sits behind it). The leading +x end enters the mouth first. At align the
leading end stands FRONT_OFF_M outside the mouth. At the end of the insert the gripped end is
SETBACK_M inside the mouth, so the part is fully inside the opening.

Segments use the (name, duration, angles, ff) format of motion.Pick (motor order, 43 joints).
"""
import json
import os as _os_ir
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

from .motion import Unreachable, _Arm, _layout, DEADLINE_CLOCK, SEARCH_CLOCK, PLAN_CPU_BUDGET
from .reach_pair_order import recorded_pairs
import os as _os_rpo
PREFIX_SHARE = .5   # staged search: the waist screen, and each prefix, may spend this fraction of the budget on IK restarts (development)
REACH_PAIR_ORDER = _os_rpo.environ.get('TRIM_PLACE_REACH_PAIR_ORDER', '0') == '1'   # development, default off

FRONT_OFF_M = .030      # leading end stands this far outside the mouth at align
SETBACK_M = .006        # gripped end finishes this far INSIDE the mouth (source S13 placement: x=+0.006)
RAISE_S, ALIGN_S, INSERT_S = 1.65, .6, 2.70   # raise mirrors the 1.65 s turn; insert = withdraw
RELEASE_S, RETRACT_S, RETRACT_M, WALK_S = .6, 1.5, .25, 1.5
WALK_DROPS_M = (.25, .20, .15, .10, .05)   # walking posture: lower the empty wrist by the first reachable drop
N_RAISE, N_RAISE_PITCH, N_HOLD, N_INSERT, N_MOVE = 40, 24, 12, 120, 24
SQUEEZE_S, N_SQUEEZE = .5, 30   # extra closure before the raise (dev squeeze option)
PART_BODY, PART_GEOM = 'insert_part', 'insert_part_geom'
RACK_BODIES = ('target_cart', 'source_cart')
HAND_PREFIX = 'right_hand_'
WRIST_PARENT = 'right_wrist_yaw_link'   # the part is welded here; not a clearance partner
PART_QUERY_M = .05                       # distance queries are capped at this range
PUSH_STOP_M = .015          # push variant: insert stops where hand-to-rack clearance first falls below this
PUSH_S = .6                 # push variant: push segment duration
PUSH_BACK_M = .05           # push variant: retract after release, then the push starts from here
PUSH_CLEAR_MIN_MM = 5.      # push variant: an offset is accepted only if the hand keeps this clearance everywhere
PUSH_FRAC = .5             # push variant: finger closure during the push (0 open, 1 closed)
N_PUSH = 60
PUSH_MAX_M = .40                 # palm push: search range for the contact origin
LIMP_RAMP_S = .3                 # limp release: finger gains ramp to zero over this
# stages in which the fingers are closed on the part (the measured-finger hand check applies to these only)
CLOSED_FINGER_STAGES = ('squeeze', 'raise trim', 'align at mouth', 'insert')
LIMP_HOLD_S = .3                 # limp release: wrist still before the withdraw
LIMP_BACK_M = .06                # limp release: withdraw distance (60 mm)
LIMP_SPEED_M_S = .02             # limp release: withdraw speed (<= 20 mm/s)
PUSH_REACH_TOL_M = .003          # the palm must reach the setback to within this
LOWER_S = .8                     # place: lower-to-contact segment (hover -> floor backstop)
N_LOWER = 24
RELEASE_OPEN_S = 1.0            # place: slow open, index/middle first, thumb last
N_RELEASE = 40
SETTLE_S = .5                   # place: settle after release, before any push
PARTNER_TARGET_MM = 31.   # place (lean): partner-side clearance target (rule >= 29.9 mm)
# DEVELOPMENT, default off (TRIM_PLACE_SUPPORTED_RELEASE=1): after the insert the part is set down onto the CAD row-1 shelf
# before the fingers open, so the release is supported, not a free fall (planned; support is detected by the policy).
SUPPORTED_RELEASE = _os_ir.environ.get('TRIM_PLACE_SUPPORTED_RELEASE', '0') == '1'
# DEVELOPMENT (NOTES 39w, B): swept release. Transient samples (closed-to-open, first retract samples) need no penetration only;
# the full per-body margins apply at the end of the lift-and-retract sweep. Default off; gate pending.
RELEASE_SWEPT = _os_ir.environ.get('TRIM_RELEASE_SWEPT', '0') == '1'
# DEVELOPMENT, default off (TRIM_RELEASE_START_DEPTH=1; requires TRIM_RELEASE_SWEPT; NOTES 39ad amendment 1): the swept
# release reference is each finger body's measured starting depth (minus 0.1 mm) instead of zero.
RELEASE_START_DEPTH = _os_ir.environ.get('TRIM_RELEASE_START_DEPTH', '0') == '1' and RELEASE_SWEPT
START_DEPTH_TOL_M = 1e-4
# DEVELOPMENT, default off (TRIM_RETRACT_REVERSED=1; requires TRIM_RELEASE_START_DEPTH; NOTES 39ad amendment 2): the
# supported-release retract is the set-down and insert track reversed, at the smallest common finger opening that passes.
RETRACT_REVERSED = _os_ir.environ.get('TRIM_RETRACT_REVERSED', '0') == '1' and RELEASE_START_DEPTH
# DEVELOPMENT (NOTES 39w, C): set-down end hand-rack margin refused when on. Default off: sign-feasible plans carry the margin slack.
SETDOWN_MARGIN_GATE = _os_ir.environ.get('TRIM_SETDOWN_MARGIN_GATE', '0') == '1'
SETDOWN_S, N_SETDOWN, SETDOWN_OVER_M = 1.0, 24, .0025   # set-down duration, knots, overtravel into the shelf (m)
# DEVELOPMENT, default off (TRIM_SETDOWN_PRELOAD=1; NOTES 39ad): the set-down end stops at the support contact plus a
# small press, not 2.5 mm past it. Tolerance stated before any run: the hand-derived part origin at the set-down end must
# agree with the planned contact height within SETDOWN_AGREE_M. The preload value (0.3 mm) was set after one trial at 0.5 mm (NOTES 39ad).
SETDOWN_PRELOAD_ON = _os_ir.environ.get('TRIM_SETDOWN_PRELOAD', '0') == '1'
SETDOWN_PRELOAD_M = .0003          # chosen after the 0.5 mm trial sat at the tolerance (IK residual 0.4 um; NOTES 39ad)
SETDOWN_AGREE_M = .0005
# per-body clearance margins (NOTES 39e, a pre-scan design correction): each hand body must keep its own rule distance plus its
# own RSS tracking budget. Rack budget: arm term plus the grip-phase finger residual (measured, squeeze to insert). Part
# budget: arm term plus the free-motion finger residual (retract, fingers settled open, contact lost). Both from the bench logs
# (drifted-base control; NOTES 39c) and the planner Jacobians at the release posture. Rule distances: rack 2 mm, part 3 mm.
RACK_RULE_MM, PART_RULE_MM = 2., 3.
BODY_BUDGET_RACK_MM = {'right_wrist_yaw_link': 1.74, 'right_hand_thumb_0_link': 1.72, 'right_hand_thumb_1_link': 1.00,
                       'right_hand_thumb_2_link': 6.91, 'right_hand_index_0_link': 2.97, 'right_hand_index_1_link': 4.40,
                       'right_hand_middle_0_link': 2.15, 'right_hand_middle_1_link': 2.74}
BODY_BUDGET_PART_MM = {'right_wrist_yaw_link': 1.24, 'right_hand_thumb_0_link': 2.18, 'right_hand_thumb_1_link': 2.97,
                       'right_hand_thumb_2_link': 3.39, 'right_hand_index_0_link': 1.55, 'right_hand_index_1_link': 2.75,
                       'right_hand_middle_0_link': 1.50, 'right_hand_middle_1_link': 3.50}


def candidate_in_hand_prior(candidate):
    """Part pose in the wrist (hand) frame from a library grasp, the planner's T_wrist_part prior. The library writes T_part_hand
    as the hand pose in the part frame (grasps.py: T_world_hand = T_world_part @ T_part_hand), so the prior is its inverse. The
    engine's estimator uses the same prior (policy.py, prior = inv(T_part_hand)). The planner's own sign check reads T_part_hand.
    NOTES 39f: the c80 hold's in-hand pose is 45.6 mm and 15.2 deg from this prior (the hold is not the nominal grasp)."""
    return np.linalg.inv(np.asarray(candidate['T_part_hand'], float))


# Slot-calibration error (NOTES 39i, renamed from ESTIMATOR_T_MM): destination-slot pose calibration, worst translation per row of
# validation/december/4f_slot_cal_eval_20261214.json (2 slots x 10 draws, simulation): max 4.76 mm. One RSS term per body.
SLOT_CAL_T_MM = 4.76
# Arm tracking residual, max joint (rad), drifted-base control (NOTES 39: arm qerr, ARM_VEL_REF on); mapped to the part by the lever.
ARM_QERR_MAX_RAD = 0.0092
# In-hand estimate error vs truth (NOTES 39j): held-out 611 batch, issued frames, per run max over 58 OK runs (validation/december/
# heldout611/heldout611_analysis.json, runs[].raw.issued_err_mm_max / issued_err_deg_max). Max used, not p95: n = 58 < 60.
IN_HAND_T_MM = 3.3988
IN_HAND_R_DEG = 0.9981


def _margin_mm(body, kind, lever_m=0.):
    """Clearance (mm) a pair must keep, by pair kind (NOTES 39l; in-hand terms are NOT in the hand-rack pair).
    'rack': hand body vs rack. Rule + RSS(own tracking and finger budget, slot calibration of the rack pose). No in-hand term:
            the hand follows the planned trajectory up to tracking; the in-hand error does not move the hand.
    'part': hand body vs part pieces. Rule + RSS(own part budget, in-hand translation, in-hand rotation x lever). The in-hand
            error moves the part relative to the hand. lever_m is the part lever (part origin to farthest part point, NOTES 39l).
    'partrack': part pieces vs rack or shelf. Rule + RSS(slot calibration, in-hand translation, in-hand rotation x lever,
            arm tracking x lever). lever_m is the part lever; body is ignored.
    A body without a budget entry takes the largest budget of its kind (conservative; NOTES 39e)."""
    rot_mm = 1e3 * float(lever_m) * float(np.radians(IN_HAND_R_DEG))
    ih2 = IN_HAND_T_MM ** 2 + rot_mm ** 2
    if kind == 'rack':
        own = BODY_BUDGET_RACK_MM.get(body, max(BODY_BUDGET_RACK_MM.values()) if BODY_BUDGET_RACK_MM else 0.)
        return RACK_RULE_MM + float(np.sqrt(own ** 2 + SLOT_CAL_T_MM ** 2))
    if kind == 'part':
        own = BODY_BUDGET_PART_MM.get(body, max(BODY_BUDGET_PART_MM.values()) if BODY_BUDGET_PART_MM else 0.)
        return PART_RULE_MM + float(np.sqrt(own ** 2 + ih2))
    if kind == 'partrack':
        arm_mm = 1e3 * float(lever_m) * ARM_QERR_MAX_RAD
        return PART_RULE_MM + float(np.sqrt(SLOT_CAL_T_MM ** 2 + ih2 + arm_mm ** 2))
    raise ValueError('unknown pair kind %r' % (kind,))
FINGER_LIMIT_MARGIN_RAD = .02             # supported release: margin kept from a finger joint limit (logged)
FINGER_OPEN_MAX_SCALE = 3.               # supported release: opening may go this far past the planned open posture, within the limits
SUPPORT_TOL_MM = .5             # bottom within this of the slot floor counts as floor-supported
ROT_X_90 = Rotation.from_rotvec([np.pi / 2, 0., 0.]).as_matrix()  # quat wxyz (0.7071, 0.7071, 0, 0)
X_AXIS = np.array([1., 0., 0.])
# post-release push replan (plan_push_from): all distances in metres, speeds in m/s
PUSH_STANDOFF_M = .030          # the leading hand point stands this far behind the trailing end-face centre (-x)
PUSH_CLEAR_MM = 10.             # hand-to-rack and hand-to-part clearance on the approach and the retract
PUSH_SETBACK_M = SETBACK_M      # the trailing end finishes this far inside the mouth ...
PUSH_OVERTRAVEL_M = .002        # ... and is driven this much further (overtravel)
PUSH_SPEED_M_S = .020           # peak wrist speed on the push, approach and retract (smoothstep peak = 1.5 x mean)
PUSH_DS_M = .002                # push waypoint spacing
APPROACH_DS_M = .003            # approach waypoint spacing
PUSH_PITCHES_DEG = tuple(float(p) for p in range(-60, 61, 15))   # palm: wrist pitch about world y, searched
PUSH_EXT_M = (0., .01, .02, .03, .04, .05, .06)   # approach: extra back-off (-x) before the lateral move
PUSH_AWAY_M = .05               # retract after the push: 50 mm in -x
PUSH_AWAY_MAX_M = .10           # the retract is lengthened in 10 mm steps up to this while the hand is too close
PUSH_FACE_TOL_M = .0015         # end-face vertices: within this of the minimum body-x (the -x cap)
PUSH_QUERY_M = .2               # closest-point query range for the hand-to-part geometry
PUSH_LEAD_M = .005
PUSH_PATCH_DEPTH_M = .060       # push patch: CAD surface within this of the trailing end
PUSH_PATCH_BAND_M = .015       # push patch: within this of the COM height (CAD y)
PUSH_REST_M = .003             # whole-part gate: no vertex below the floor top by more than this
SHELF_LIFT_GRID_M = (0.01, 0.02, 0.03, 0.04, 0.06)   # supported release: candidate hand lifts (m) before the -x retract
SAMPLED_LIFT_GRID_M = (0.03, 0.06)   # supported release: the sampled retract directions, first 30 and 60 mm
RETRACT_DIRS_N, RETRACT_DIR_MIN_Z = 64, -0.2   # supported release: Fibonacci sample of directions, z >= this (away from the shelf)


def _fib_dirs(n):
    """n unit vectors spread over the sphere (Fibonacci lattice, deterministic, no seed)."""
    i = np.arange(n) + .5
    z = 1. - 2. * i / n
    phi = np.pi * (1. + 5. ** .5) * i
    r = np.sqrt(1. - z * z)
    return list(np.stack([r * np.cos(phi), r * np.sin(phi), z], 1))
# DEVELOPMENT, default off (TRIM_RELEASE_ROBUST=1 or plan(release_robust=True); NOTES 39aw): after the release the retract is the
# first straight wrist retreat (lengths ascending, then directions -x, +z and the sampled set) that keeps the hand off the
# released part at the estimate AND at the six estimator-sized in-hand cases (hand trajectory fixed, part perturbed), keeps
# the existing zero hand-rack limit, and has no hand self-collision. No threshold is changed.
RELEASE_ROBUST = _os_ir.environ.get('TRIM_RELEASE_ROBUST', '0') == '1'
ROBUST_LEN_M = (.005, .010, .020, .030, .045, .060, .100, .150, .200, RETRACT_M)
ROBUST_BACK_M = (.02, .04, .06, .10, .15, .25)   # NOTES 39ax: two-segment back-off distance (m, -x)
ROBUST_LIFT_M = (.01, .02, .03, .04, .06)         # NOTES 39ax: two-segment lift height (m, +z), = SHELF_LIFT_GRID_M
ROBUST_PERT_T_MM, ROBUST_PERT_R_DEG = 1.5, 0.4


def robust_in_hand_cases(T):
    """The in-hand case set of NOTES 39av/39aw: the estimate T (wrist frame) and six estimator-sized perturbations
    (translation ROBUST_PERT_T_MM along each wrist axis; rotation ROBUST_PERT_R_DEG about each wrist axis, left-multiplied).
    Returns [(name, T_case)], the estimate first."""
    T = np.asarray(T, float)
    out = [('nominal', T)]
    for k, ax in enumerate('xyz'):
        e = np.zeros(3); e[k] = 1.0
        Tt = T.copy(); Tt[:3, 3] += ROBUST_PERT_T_MM * 1e-3 * e
        out.append(('t%s+%.1fmm' % (ax, ROBUST_PERT_T_MM), Tt))
        Tr = T.copy(); Tr[:3, :3] = Rotation.from_rotvec(np.radians(ROBUST_PERT_R_DEG) * e).as_matrix() @ T[:3, :3]
        out.append(('r%s+%.1fdeg' % (ax, ROBUST_PERT_R_DEG), Tr))
    return out
SEPARATE_LIFT_M = .020         # release: the hand lifts this far along the clearance gradient (+z fallback), fingers open, before any -x motion
PUSH_LOCK_TOL_M = .0015         # pre-contact point convergence (hand closest point to its target)
# waist search (plan_waist_search, development, default off): waist triples (yaw, roll, pitch; qpos 19:22) in radians
WAIST_MARGIN_RAD = .05          # candidates stay this far inside the model's waist joint limits
WAIST_ALIGN_OFFSETS = ((0., -.3, .3, -.6, .6), (0., .2, -.2, .4, -.4), (0., .2, .4, -.2))   # about the configured torso_align
WAIST_END_OFFSETS = ((0., -.3, .3, -.6, .6), (0., .2, -.15, -.3, -.5, -.7), (0., -.2, -.4, .1))  # about the configured torso_end
WAIST_SCREEN_RAISE_KNOTS = 13   # coarse knots of the slerp raise in the align screen (the plan uses N_RAISE)
WAIST_SCREEN_STEP_RAD = .6      # largest arm joint step between coarse raise knots in the screen
WAIST_SCREEN_INSERT_U = (1., .9)   # insert fractions checked (static IK) in the end screen
WAIST_SCREEN_SEEDS = 8          # fixed planner seeds tried per pose in the end screen, after the align posture
WAIST_SCREEN_ALIGN_KEEP = 4     # torso_align candidates (nearest the configured one) carried to the end screen
WAIST_MAX_PLANS = 8             # full plan() calls per search, the configured pair included
# DEVELOPMENT, default off (TRIM_PLACE_NUDGE_SEARCH=1, or plan_insert(nudge_search=True)). Retract nudge options tried by
# plan_nudge_search: the first is no nudge; the rest are the six world axes at each magnitude (m). Chosen by computed clearance.
NUDGE_MAGS_M = (.002, .004, .006)
NUDGE_DIRS = ((1., 0., 0.), (-1., 0., 0.), (0., 1., 0.), (0., -1., 0.), (0., 0., 1.), (0., 0., -1.))
# DEVELOPMENT, default off (TRIM_PLACE_STAGED_SEARCH=1, or plan_insert(staged_search=True)): engine-mode search over torso
# pairs and nudge options, with a planning time budget (seconds). It stops at the first strict pass and refuses with an
# Unreachable 'planning budget exceeded' when the budget is spent. Must stay under the sensor reply guard (70 s).
ENGINE_PLAN_BUDGET_S = 55.
# CPU-budget mode only (TRIM_PLAN_CPU_BUDGET=1, NOTES 39ba). Best-effort wall backstop, checked between search units only
# (screen, prefix, tail); it does not bound a single unit, and the arm IK restart deadline stays on CPU time in this mode.
# Default 60 s keeps an engine-facing run under the 70 s sensor guard. The planner-only study sets a large value (see NOTES 39ba).
WALL_BACKSTOP_S = float(_os_ir.environ.get('TRIM_PLAN_CPU_WALL_BACKSTOP_S', '60'))


def _cad(root, part_id):
    """Convex hull vertices (part frame), bounding box, and the scene part record."""
    scene = json.loads((Path(root) / 'scene.json').read_text())
    part = [p for p in scene['parts'] if p['id'] == part_id][0]
    raw = np.fromfile(Path(root) / part['visual'], offset=84,
                      dtype=[('normal', '<f4', (3,)), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
    V = np.unique(raw['xyz'].astype(float).reshape(-1, 3), axis=0)
    hull = ConvexHull(V)
    return V[hull.vertices], V.min(0), V.max(0), part


def _cad_triangles(root, part_id):
    """CAD visual triangles (N, 3, 3) in the part body frame (same origin as the hull)."""
    scene = json.loads((Path(root) / 'scene.json').read_text())
    part = [p for p in scene['parts'] if p['id'] == part_id][0]
    raw = np.fromfile(Path(root) / part['visual'], offset=84,
                      dtype=[('normal', '<f4', (3,)), ('xyz', '<f4', (3, 3)), ('tag', '<u2')])
    return raw['xyz'].astype(float)


_PIECES = {}


def _collision_pieces(root, part_id):
    """Convex collision pieces of any scene part (body frame, same origin as its CAD): the manifest collision files
    compiled as convex meshes, read back the same way as the part1 bench pieces (mesh vertices in the mesh frame,
    mapped by the geom pose). Used for every part, part1 included (design-tree collision manifest)."""
    scene = json.loads((Path(root) / 'scene.json').read_text())
    part = [p for p in scene['parts'] if p['id'] == part_id][0]
    spec = mj.MjSpec()
    body = spec.worldbody.add_body(name='collision_' + part_id)
    for i, f in enumerate(part['collision']):
        spec.add_mesh(name='h%d' % i, file=str((Path(root) / f).resolve()))
        body.add_geom(name='h%d' % i, type=mj.mjtGeom.mjGEOM_MESH, meshname='h%d' % i, contype=0, conaffinity=0)
    ms = spec.compile()
    out = []
    for g in range(ms.ngeom):
        mid = ms.geom_dataid[g]
        adr, n = ms.mesh_vertadr[mid], ms.mesh_vertnum[mid]
        out.append(ms.mesh_vert[adr:adr + n].astype(float) @ mj_quat_to_mat(ms.geom_quat[g]).T + ms.geom_pos[g])
    return out


def _part_pieces(root, part_id='part1'):
    """The part's convex collision pieces (body frame, same origin as the CAD), from the design tree's collision
    manifest (scene.json parts[].collision). Cached per (root, part). The policy side never reads the assembled scene:
    the former bench-model route was replaced by this; test_design_contract checks the piece sets match."""
    key = (str(root), part_id)
    if key not in _PIECES:
        _PIECES[key] = _collision_pieces(root, part_id)
    return _PIECES[key]


def _insert_model(root, part_id='part1'):
    """approach.xml plus one massless part body welded to the right wrist, made of the bench's convex collision
    pieces (the same set the bench collides through, not one hull: a hull fills the concave interior).

    The part geoms have no contacts (contype = conaffinity = 0). Clearance to racks and robot is measured with
    explicit distance queries (_pieces_dist), so the hand grip never needs a contact mask."""
    spec = mj.MjSpec.from_file(str(Path(root) / 'approach.xml'))
    hull, lo, hi, part = _cad(root, part_id)
    body = spec.body(WRIST_PARENT).add_body(name=PART_BODY, pos=[0., 0., 0.], quat=[1., 0., 0., 0.])
    if part_id != 'part1':
        # Massless in the planner (no dynamics here). The derived inertia of the thin part3 piece set is numerically
        # degenerate, so the body inertia is set explicitly; the part1 model keeps its derived inertia unchanged.
        body.explicitinertial = True
        body.mass = 1e-6
        body.fullinertia = [1e-9, 1e-9, 1e-9, 0., 0., 0.]
    for i, V in enumerate(_part_pieces(root, part_id)):
        spec.add_mesh(name='%s_%d_mesh' % (PART_GEOM, i), uservert=V.flatten().tolist())
        body.add_geom(name='%s_%d' % (PART_GEOM, i), type=mj.mjtGeom.mjGEOM_MESH, meshname='%s_%d_mesh' % (PART_GEOM, i),
                      density=1e-9, contype=0, conaffinity=0)
    return spec.compile(), lo, hi, part


def _undo_turn(R_part_hold):
    """Reverse of the downward turn. The turn pitches the wrist about world y from a pre-turn pose.

    Returns (R_pre, pitch): the part orientation with the long axis horizontal along +x, and the
    pitch about world y that the turn applied. The residual roll is then corrected to ROT_X_90."""
    best = None
    for th in np.linspace(0., np.pi, 3601):
        R = _rot_y_world(-th) @ R_part_hold
        err = np.linalg.norm(R[:, 0] - np.array([1., 0., 0.]))
        if best is None or err < best[0]:
            best = (err, th, R)
    _, th, R_pre = best
    return R_pre, th


def _rot_y_world(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def mj_quat_to_mat(quat):
    out = np.empty(9)
    mj.mju_quat2Mat(out, np.ascontiguousarray(quat, dtype=float))
    return out.reshape(3, 3)


def _quat_wxyz(R):
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return np.array([w, x, y, z])


def end_patch(tris, com_y, depth=PUSH_PATCH_DEPTH_M, band=PUSH_PATCH_BAND_M):
    """Push patch from the CAD: the -x facing triangles within `depth` of the trailing end and within `band` of the
    COM height (CAD y, which maps to world z). tris: (N, 3, 3) body-frame triangles. Returns (centroid, area_m2) with
    the centroid area-weighted, or None if no such surface exists."""
    T = np.asarray(tris, float)
    c = T.mean(axis=1)
    cr = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    A = 0.5 * np.linalg.norm(cr, axis=1)
    nu = cr / np.maximum(np.linalg.norm(cr, axis=1), 1e-15)[:, None]
    m = (c[:, 0] <= T[:, :, 0].min() + depth) & (nu[:, 0] < -0.5) & (np.abs(c[:, 1] - com_y) <= band)
    if not m.any():
        return None
    # average only the rearmost 5 mm of the selection: a centroid over the full depth can sit in air
    rear = c[m][:, 0].min() + 5e-3
    sel = np.where(m)[0][c[m][:, 0] <= rear]
    return np.average(c[sel], axis=0, weights=A[sel]), float(A[sel].sum())


def end_face(verts, p, R, patch=None):
    """Trailing (-x) end cap of a part at world pose (p, R).

    verts: (N, 3) part vertices in the part body frame (CAD frame; the long axis is body x). The cap is the set of
    vertices within PUSH_FACE_TOL_M of the minimum body x, so it is found in the part frame and stays correct under
    the roll and yaw of a leaning part. Returns the cap centre (world), its outward normal (world, toward -x), and
    x_min: the minimum world x over all vertices (the trailing end that place_eval scores as the setback)."""
    V = np.asarray(verts, float)
    p, R = np.asarray(p, float), np.asarray(R, float)
    cap = V[V[:, 0] <= V[:, 0].min() + PUSH_FACE_TOL_M]
    c_body = cap.mean(axis=0)
    if len(cap) >= 3:
        n_body = np.linalg.svd(cap - c_body)[2][-1]        # least-variance direction of the cap footprint
    else:
        n_body = np.array([-1., 0., 0.])
    n_w = R @ n_body
    n_w = n_w / np.linalg.norm(n_w)
    if n_w[0] > 0:
        n_w = -n_w
    W = V @ R.T + p
    centre_body, src = c_body, 'cap'
    if patch is not None:           # push patch (broad -x facing CAD surface at COM height) replaces the tab centre
        centre_body, src = np.asarray(patch[0], float), 'patch'
    return dict(centre=R @ centre_body + p, normal=n_w, x_min=float(W[:, 0].min()), n_vertices=int(len(cap)),
                source=src, patch_area_mm2=None if patch is None else round(1e6 * float(patch[1]), 1))


def pre_contact_target(face_centre, standoff=PUSH_STANDOFF_M):
    """Point the leading hand point must reach: `standoff` behind (-x) the end-face centre, at its y and z."""
    return np.asarray(face_centre, float) - np.array([standoff, 0., 0.])


def _steps(length):
    """Number of approach waypoints for a leg of this length (m), at APPROACH_DS_M spacing, at least the two ends."""
    return max(2, int(np.ceil(float(length) / APPROACH_DS_M)) + 1)


def _lerp_poses(p_a, R_a, p_b, R_b, n):
    """n wrist poses from (p_a, R_a) to (p_b, R_b): linear position, slerp rotation."""
    sl = Slerp([0., 1.], Rotation.from_matrix([R_a, R_b]))
    return [((1. - u) * np.asarray(p_a, float) + u * np.asarray(p_b, float), sl(u).as_matrix())
            for u in np.linspace(0., 1., n)]


def limp_mode_requested(release_mode):
    """True when the release is the limp release (no open stage)."""
    return release_mode == 'limp'



def _copy_plan_state(st):
    """Fresh copy of a plan prefix state: arrays and containers copied, functions (closures) shared."""
    import copy
    out = {}
    for k, v in st.items():
        out[k] = v if callable(v) and not isinstance(v, (list, dict, np.ndarray)) else copy.deepcopy(v)
    return out

class SetDownDone(Exception):
    """DEVELOPMENT: raised by _plan_prefix after the supported set-down when plan_setdown asks for the set-down only."""
    def __init__(self, info):
        super().__init__('set-down reached')
        self.info = info


class InsertPlanner:
    """Plan one insertion from an estimated dock base and an estimated in-hand transform.

    base:       7-vector pelvis pose (x, y, z, quat wxyz) of the dock estimate.
    torso_end:  optional waist triple (qpos 19:22) that the torso sweeps to during the insert.
    mouth_x, y_c, z_c: estimated mouth plane and opening centre (default: nominal scene.json).
    """

    def __init__(self, root, dest_slot, base, *, torso_align=None, torso_end=None, mouth_x=0., y_c=None,
                 z_c=None, part_id='part1'):
        self.root = Path(root)
        _, slots, _ = _layout(self.root)
        op = slots[dest_slot]
        # The policy's design tree (sensor_contract.design_tree) does not export 'compatible'; there the work order,
        # which job.py only issues for a compatible destination, decides. The full tree still checks the field.
        compatible = op.get('compatible')
        if not op['mode'].startswith('insert') or (compatible is not None and part_id not in compatible):
            raise ValueError('slot %s is not an insertion opening for %s' % (dest_slot, part_id))
        self.part_id = part_id
        self.slot = dest_slot
        self.floor_z = float(op['floor_m'])
        # pos[0] is the mouth plane (the floor runs from it to pos0 + size0), pos[1] the centre
        self.slot_xy = [(float(op['pos'][0]), float(op['pos'][0]) + float(op['size'][0])),
                        (float(op['pos'][1]) - float(op['size'][1]) / 2, float(op['pos'][1]) + float(op['size'][1]) / 2)]
        self.y_c = float(op['pos'][1] if y_c is None else y_c)
        self.z_c = float(op['pos'][2] if z_c is None else z_c)
        self.mouth_x = float(mouth_x)
        self.base = np.asarray(base, float).copy()
        self.torso_align = None if torso_align is None else np.asarray(torso_align, float)
        self.torso_end = None if torso_end is None else np.asarray(torso_end, float)
        self.m, self.lo, self.hi, self.part = _insert_model(self.root, part_id)
        self.hull_V = _cad(self.root, part_id)[0]     # CAD hull vertices in the part body frame (the mesh in the model)
        self.tris = _cad_triangles(self.root, part_id)
        self.patch = end_patch(self.tris, float(self.part['com_m'][1]))   # push patch at the COM height (CAD y)
        if np.abs(self.lo + self.hi).max() > 1e-3:
            raise ValueError('CAD origin is not at the bounding-box centre')
        self.mass = float(self.part['mass_kg'])
        self.com = np.asarray(self.part['com_m'], float)
        self.part_body = self.m.body(PART_BODY).id
        self.piece_geoms = np.array([self.m.geom('%s_%d' % (PART_GEOM, i)).id for i in range(len(_part_pieces(self.root, part_id)))], dtype=int)
        self.piece_set = set(int(g) for g in self.piece_geoms)
        self.piece_R = np.array([mj_quat_to_mat(self.m.geom_quat[g]) for g in self.piece_geoms])
        self.arm = self._bind_arm()
        self.rack_geoms, self.robot_geoms, self.hand_geoms = [], [], []
        self.palm_geoms = []
        for g in range(self.m.ngeom):
            name = self.m.body(self.m.geom_bodyid[g]).name
            if g in self.piece_set or g == self.arm.floor or name == 'world':
                continue
            if name in RACK_BODIES:
                self.rack_geoms.append(g)
            elif name.startswith(HAND_PREFIX) or name == WRIST_PARENT:
                # hand and palm collision geoms (the palm is on the wrist link); visual-only geoms are skipped
                if self.m.geom_contype[g] or self.m.geom_conaffinity[g]:
                    self.hand_geoms.append(g)
                    if name == WRIST_PARENT:
                        self.palm_geoms.append(g)
            elif not name.startswith(HAND_PREFIX) and name != WRIST_PARENT:
                self.robot_geoms.append(g)
        self.report = {}
        self.in_hand_pose_clear = False   # True: in-hand stages check the part at its in-hand pose (see _clearance_in_hand)
        self._seeds = np.random.default_rng(20261218).uniform(.03, .97, size=(40, 7))

    def _bind_arm(self):
        """The _Arm bookkeeping (gains, limits, motor order, finger names) on the augmented model."""
        arm = _Arm(self.root)           # cached approach model, used only for its tables
        m = self.m
        arm.m, arm.d = m, mj.MjData(m)
        arm.J = np.empty((6, m.nv))
        arm.hand = m.body(WRIST_PARENT).id
        arm.pelvis = m.body('pelvis').id
        arm.feet = [m.body(k + '_ankle_roll_link').id for k in ('left', 'right')]
        arm.floor = m.geom('floor').id
        arm.motor = m.actuator_trnid[:, 0]
        arm.order = m.jnt_qposadr[arm.motor] - 7
        arm.limit = m.jnt_actfrcrange[arm.motor, 1].copy()
        arm.ranges = m.jnt_range[30:37].T
        arm.fingers = [m.joint(i).name for i in range(m.njnt - 7, m.njnt)]
        return arm

    # ---- kinematics ---------------------------------------------------------------------
    def set_in_hand(self, T_wrist_part):
        T = np.asarray(T_wrist_part, float)
        if T.shape != (4, 4) or not np.isfinite(T).all() or abs(np.linalg.det(T[:3, :3]) - 1) > 1e-3:
            raise ValueError('T_wrist_part must be a finite SE(3) matrix')
        self.T_wp = T
        self.m.body_pos[self.part_body] = T[:3, 3]
        self.m.body_quat[self.part_body] = _quat_wxyz(T[:3, :3])

    def _fk(self, q):
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        return d.xpos[self.arm.hand].copy(), d.xmat[self.arm.hand].reshape(3, 3).copy()

    def _part_lever(self, q):
        """Part lever (m) at posture q (NOTES 39l). The in-hand error is measured for the part origin (T_wrist_part), so a
        rotation error acts about the origin: a part point p moves by about |t| + r*|p - origin|. The lever is the largest
        |p - origin| over the part pieces, bounding-sphere form (centre distance plus half-size): an upper bound."""
        pose = self._part_pose(q)
        self._pieces_dist(self.arm.d, self.hand_geoms, PART_QUERY_M, (pose[:3, 3], pose[:3, :3]))   # places the pieces
        cp, hp = self._aabb(self.arm.d, self.piece_geoms)
        return float(np.max(np.linalg.norm(cp - pose[:3, 3], axis=1) + np.linalg.norm(hp, axis=1)))

    def _mg(self, b, kind):
        """Clearance margin (mm) for pair kind at the current prefix's part lever (see _margin_mm, _part_lever)."""
        return _margin_mm(b, kind, self._lever_part)

    def _part_pose(self, q):
        p, R = self._fk(q)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, p
        return T @ self.T_wp

    def _wrist_for_part(self, R_part, p_part):
        """Wrist pose (position, rotation) that places the part origin at p_part with R_part."""
        Rw = R_part @ self.T_wp[:3, :3].T
        return p_part - Rw @ self.T_wp[:3, 3], Rw

    def _solve_near(self, q, p, R):
        """IK from the previous posture. A large joint step, or a failed solve, triggers a search over
        fixed-seed random arm postures; the converged solution closest to q is kept (branch switch)."""
        try:
            cand = self.arm.solve(q, p, R)
            if np.abs(cand[36:43] - q[36:43]).max() <= .12:
                return cand
            first = cand
        except Unreachable as exc:
            first = None
            failure = exc
        lo, hi = self.arm.ranges
        best = None if first is None else (np.abs(first[36:43] - q[36:43]).max(), first)
        for seed in self._seeds:
            s = q.copy()
            s[36:43] = lo + (hi - lo) * seed
            try:
                cand = self.arm.solve(s, p, R)
            except Unreachable:
                continue
            step = np.abs(cand[36:43] - q[36:43]).max()
            if best is None or step < best[0]:
                best = (step, cand)
        if best is None:
            raise failure
        return best[1]

    def _ik_track(self, q, poses, torso=None):
        q = q.copy()
        out = []
        for k, (p, R) in enumerate(poses):
            if torso is not None:
                q[19:22] = torso[k]
            q = self._solve_near(q, p, R)
            out.append(q.copy())
        if len(out) > 1 and np.max(np.abs(np.diff(out, axis=0))) > .28:
            raise Unreachable('discontinuous insert track')
        return out

    def _place_pieces(self, d, pose):
        """Place every part piece at world pose (p, R): body origin p, body rotation R (the model's piece offsets kept)."""
        p, Rb = pose
        g = self.piece_geoms
        d.geom_xpos[g] = p + (Rb @ self.m.geom_pos[g].T).T
        d.geom_xmat[g] = np.einsum('ij,njk->nik', Rb, self.piece_R).reshape(-1, 9)

    def _aabb(self, d, geoms):
        """World axis-aligned bounding boxes (centre, half-size) of geoms at their current pose."""
        c = d.geom_xpos[geoms]
        R = d.geom_xmat[geoms].reshape(-1, 3, 3)
        loc = self.m.geom_aabb[geoms]
        return c + np.einsum('nij,nj->ni', R, loc[:, :3]), np.einsum('nij,nj->ni', np.abs(R), loc[:, 3:])

    def _pieces_dist(self, d, others, distmax, pose=None):
        """Minimum distance (m) between the part pieces and the geoms `others`, capped at distmax. With pose the pieces
        are placed there first; otherwise their current kinematic pose is used. Pairs whose bounding boxes are further
        apart than distmax are skipped (the boxes enclose the geoms, so no pair is missed).
        Returns (distance, point on the piece, point on the other geom, other geom id)."""
        if pose is not None:
            self._place_pieces(d, pose)
        g, o = self.piece_geoms, np.asarray(others, dtype=int)
        cp, hp = self._aabb(d, g)
        co, ho = self._aabb(d, o)
        gap = np.abs(cp[:, None, :] - co[None, :, :]) - (hp[:, None, :] + ho[None, :, :])
        best = (float(distmax), np.zeros(3), np.zeros(3), -1)
        for i, j in np.argwhere(np.all(gap <= distmax, axis=2)):
            ft = np.zeros(6)
            dist = mj.mj_geomDistance(self.m, d, int(g[i]), int(o[j]), distmax, ft)
            if dist < best[0]:
                best = (float(dist), ft[:3].copy(), ft[3:].copy(), int(o[j]))
        return best

    def _clearance_in_hand(self, q):
        """(part-to-rack, part-to-robot) at posture q with the part in the hand at its pose there (FK x T_wp)."""
        d = self.arm.d
        pose = self._part_pose(q)
        pz = (pose[:3, 3], pose[:3, :3])
        dr = self._pieces_dist(d, self.rack_geoms, PART_QUERY_M, pz)[0]
        dl = self._pieces_dist(d, self.robot_geoms, PART_QUERY_M, pz)[0]
        return float(dr), float(dl)

    def _clearance(self, q, released=None):
        """(part-to-rack, part-to-robot) minimum distance at posture q, metres (hand excluded).

        released: (p, R) world pose of the part once it has left the hand. The part then stays in
        the opening, so its pieces are placed there and the robot distance is not defined (None)."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        dr = self._pieces_dist(d, self.rack_geoms, PART_QUERY_M, released)[0]
        if released is not None:
            return float(dr), None
        dl = self._pieces_dist(d, self.robot_geoms, PART_QUERY_M)[0]
        return float(dr), float(dl)
    def _margin(self, q):
        r = self.arm.ranges
        vals = [np.min(np.minimum(q[36:43] - r[0], r[1] - q[36:43]))]
        for j in range(self.m.njnt):
            adr = self.m.jnt_qposadr[j]
            if 19 <= adr <= 21:
                lo, hi = self.m.jnt_range[j]
                vals.append(min(q[adr] - lo, hi - q[adr]))
        return float(min(vals))

    # ---- planning -----------------------------------------------------------------------
    def plan(self, q_hold, T_wrist_part, candidate, push=None, squeeze=0., raise_order='pitch', stop_insert=False,
             hold_fingers=None, place=False, open_order='thumb_last', lean_wall=False, release_mode='open',
             open_frac=1.0, insert_depth_m=0., stop_m=PUSH_STOP_M, part_roll_deg=0., walk_back_m=None,
             retract_reverse=False, retract_nudge_m=0.0, retract_nudge_dir=None, hand_part_override_mm=0.0,
             finger_open=None, release_order=None, closed_from_hold=False, release_robust=None):
        """Segment list [(name, seconds, angles, ff)]. Raises Unreachable naming the stage.

        q_hold: 50-vector robot qpos at the end of the source pick. Only joints 7: are used; the
        base is replaced by self.base. T_wrist_part: part pose in the wrist frame (estimate).
        candidate: library grasp with 'T_part_hand', 'open' and 'close' finger postures.
        push: None for the direct insert (to the 6 mm setback), or dict(frac, dy, dz) for the push variant:
        insert to the stop, release, retract, push posture, push to the setback with the wrist offset
        (dy, dz) in the world frame, retract, walk.
        insert_depth_m: offset of the trailing-end target from the planned end (m, +x deeper; 0 = planned end).
        stop_m: hand-to-rack clearance (m) at which the insert stops (default PUSH_STOP_M; -1 disables the stop).
        part_roll_deg: roll of the part about the slot (x) axis applied to ROT_X_90 (0 = planned orientation).
        walk_back_m: after the release retract, back the hand out this far along -x (m) before the walk drop (None = off).
        retract_reverse: the release retract retraces the insert track (fingers at the release posture) instead of a straight -x line.
        retract_nudge_m: with retract_reverse, first move the hand this far (m) away from the released part along the plan's
        hand-part closest pair (0 = no move; the reversed track is then not IK-solved).
        retract_nudge_dir: optional world-frame 3-vector; with it the nudge goes along this direction instead of the
        closest pair (development sweep; normalised).
        finger_open: optional (thumb, middle, index) open fractions at the release (non-place release only; each is the
        fraction of the grip-to-open travel, like open_frac). None = open_frac for all fingers (default).
        release_order: None (all fingers together, default) or 'thumb_first' (thumb over the first half of the release,
        the other fingers over the second half; non-place release only).
        hand_part_override_mm: development only. A release-stage hand-part penetration no deeper than this (mm) is
        logged in report['overrides'] and not raised. 0 = the gate as it is.
        squeeze: extra closure before the raise, as a fraction of (close - open), ramped over SQUEEZE_S.
        raise_order: 'pitch' (wrist pitch back about world y, then translate and roll) or 'slerp'
        (one translate with the shortest-arc rotation to the align orientation).
        """
        return self._plan_tail(self._plan_prefix(q_hold=q_hold, T_wrist_part=T_wrist_part, candidate=candidate, push=push, squeeze=squeeze, raise_order=raise_order, stop_insert=stop_insert, hold_fingers=hold_fingers, place=place, open_order=open_order, lean_wall=lean_wall, release_mode=release_mode, open_frac=open_frac, insert_depth_m=insert_depth_m, stop_m=stop_m, part_roll_deg=part_roll_deg, walk_back_m=walk_back_m, retract_reverse=retract_reverse, retract_nudge_m=retract_nudge_m, retract_nudge_dir=retract_nudge_dir, hand_part_override_mm=hand_part_override_mm, finger_open=finger_open, release_order=release_order, closed_from_hold=closed_from_hold, release_robust=release_robust))

    def _plan_prefix(self, q_hold, T_wrist_part, candidate, push=None, squeeze=0., raise_order='pitch', stop_insert=False,
             hold_fingers=None, place=False, open_order='thumb_last', lean_wall=False, release_mode='open',
             open_frac=1.0, insert_depth_m=0., stop_m=PUSH_STOP_M, part_roll_deg=0., walk_back_m=None,
             retract_reverse=False, retract_nudge_m=0.0, retract_nudge_dir=None, hand_part_override_mm=0.0,
             finger_open=None, release_order=None, closed_from_hold=False, release_robust=None):
        """Nudge-independent prefix of plan(): screen-free stages up to the release (see plan). Returns a state dict for _plan_tail."""
        robust_on = RELEASE_ROBUST if release_robust is None else bool(release_robust)
        if robust_on and (push is not None or place or release_mode != 'open' or SUPPORTED_RELEASE or walk_back_m):
            raise ValueError('release_robust is defined for the push-free, non-place open release only (no supported release)')
        if float(candidate['T_part_hand'][0][3]) > 0:
            raise ValueError('gripped end is the +x end; this planner grips the -x end only')
        if release_order not in (None, 'thumb_first'):
            raise ValueError("release_order must be None or 'thumb_first'")
        if (finger_open is not None or release_order is not None) and (place or limp_mode_requested(release_mode)):
            raise ValueError('finger_open and release_order are defined for the non-place open release only')
        # place-then-release: insert to the stop, lower to the floor, slow open, settle, then any push
        stop_insert = bool(stop_insert or place)
        if closed_from_hold and hold_fingers is None:
            raise ValueError('closed_from_hold needs hold_fingers (the measured finger posture)')
        if hold_fingers is not None and np.shape(hold_fingers) != (7,):
            raise ValueError('hold_fingers must have 7 finger joint values')
        self.set_in_hand(T_wrist_part)
        self._lever_part = self._part_lever(q_hold)
        shut = self.closed_posture(candidate)
        opened = self.arm.fingers_q(candidate['open'])
        q0 = np.asarray(q_hold, float).copy()
        q0[:7] = self.base
        q0[-7:] = shut
        if hold_fingers is not None:     # replanning from a measured posture: keep its finger closure
            q0[-7:] = np.asarray(hold_fingers, float)
        self._release_thr = None      # reset per plan; set by _release_openings when the start-depth rule is on
        if closed_from_hold:
            # DEVELOPMENT (diagnostic, default off; NOTES 39ac): the closed posture the stages drive to is the measured
            # hold posture (the 7 finger joints as the sim reports them), not the library close command. With squeeze=0
            # a finger posture that rests on the part gives no grip force in the PD law (insert_bench 1246): use with squeeze.
            shut = np.asarray(hold_fingers, float).copy()
        torso0 = q0[19:22].copy()
        self.report = dict(slot=self.slot, candidate=candidate.get('id'), failure=None)

        # place mode: the part's -y face rests on the lean wall (-y slot wall), LEAN_GAP_M off it, so the
        # wall catches a lean and the partner side keeps its clearance; the COM is centred by this offset
        y_lean = None
        if place and lean_wall:
            # origin placed so the partner-side clearance (far wall) is PARTNER_TARGET_MM, the part leaning on the
            # lean (-y) wall side; the rule needs >= 29.9 mm
            y_lean = self.slot_xy[1][1] - float(self.hi[2]) - PARTNER_TARGET_MM * 1e-3
        o_align, o_final = self.targets(centre_com=bool(place) and not lean_wall, y_override=y_lean)
        if insert_depth_m:
            o_final = o_final + np.array([float(insert_depth_m), 0., 0.])
        R_ins = ROT_X_90 if not part_roll_deg else Rotation.from_rotvec([np.radians(part_roll_deg), 0., 0.]).as_matrix() @ ROT_X_90
        hold = self._part_pose(q0)
        self.report.update(hold_origin=hold[:3, 3].round(4).tolist(), align_origin=o_align.round(4).tolist(),
                           final_origin=o_final.round(4).tolist(),
                           insert_travel_m=round(float(o_final[0] - o_align[0]), 4))
        stages = []  # (name, seconds, qs, weight_profile)
        # 0 squeeze: the fingers close further on the hold, ramped; the arm is still.
        over = shut + float(squeeze) * (shut - opened)
        sq = []
        for u in np.linspace(0., 1., N_SQUEEZE):
            v = u * u * (3 - 2 * u)
            q = q0.copy()
            q[-7:] = shut + (over - shut) * v
            sq.append(q)
        if float(squeeze) != 0.:
            stages.append(('squeeze', SQUEEZE_S, sq, 'full'))
        else:
            sq = [q0]    # no squeeze: the raise starts from the library hold exactly as before
        self.report['squeeze'] = float(squeeze)

        def run(name, fn):
            try:
                return fn()
            except Unreachable as exc:
                self.report['failure'] = '%s: %s' % (name, exc)
                raise

        # 1 raise trim: the reverse of the downward turn. Phase A pitches the wrist back about world y
        # about the wrist (the turn pivot, which keeps the part centre under the pinch). Phase B moves the
        # wrist to the align pose while rolling to ROT_X_90. A joint-space move between the postures
        # rotates the part out of the grasp (measured on the bench).
        pw_al, Rw_al = self._wrist_for_part(R_ins, o_align)
        t_al = torso0 if self.torso_align is None else self.torso_align
        Pw0, Rw0 = self._fk(q0)
        seed = sq[-1]
        if raise_order == 'pitch':
            R_pre, th = _undo_turn(self._part_pose(q0)[:3, :3])
            self.report['raise_pitch_deg'] = round(float(np.degrees(th)), 2)
            Rw_pre = _rot_y_world(-th) @ Rw0
            qa = run('raise trim', lambda: self._ik_track(
                seed, [(Pw0, _rot_y_world(-th * v) @ Rw0) for v in np.linspace(0., 1., N_RAISE_PITCH)]))
            slerp = Slerp([0., 1.], Rotation.from_matrix([Rw_pre, Rw_al]))
            seed = qa[-1]
        elif raise_order == 'slerp':
            qa = []
            slerp = Slerp([0., 1.], Rotation.from_matrix([Rw0, Rw_al]))
        else:
            raise ValueError('raise_order must be pitch or slerp')
        poses, torso_sched = [], []
        for k in range(N_RAISE):
            u = k / (N_RAISE - 1)
            s = u * u * (3 - 2 * u)
            poses.append(((1 - s) * Pw0 + s * pw_al, slerp(s).as_matrix()))
            torso_sched.append((1 - s) * torso0 + s * t_al)
        qb = run('raise trim', lambda: self._ik_track(seed, poses, torso_sched))
        raise_qs = qa + qb
        if np.max(np.abs(np.diff(raise_qs, axis=0))) > .28:
            raise Unreachable('discontinuous raise move')
        self.report['align_branch_step_rad'] = round(float(np.abs(raise_qs[-1][36:43] - q0[36:43]).max()), 4)
        stages.append(('raise trim', RAISE_S, raise_qs, 'full'))
        self.report['raise_order'] = raise_order

        # 2 align at mouth: hold the posture while the estimate is checked.
        stages.append(('align at mouth', ALIGN_S, [raise_qs[-1]] * N_HOLD, 'full'))

        # 3 insert: straight +x move, optional torso sweep (reverse of the withdraw sweep).
        def insert():
            poses = []
            for u in np.linspace(0., 1., N_INSERT):
                p = (1 - u) * o_align + u * o_final
                poses.append(self._wrist_for_part(R_ins, p))
            return poses
        t_end = t_al if self.torso_end is None else self.torso_end
        sched = [t_al + (t_end - t_al) * (k / (N_INSERT - 1)) for k in range(N_INSERT)]
        qi_full = run('insert', lambda: self._ik_track(stages[-1][2][-1], insert(), sched))
        o_stop = o_final
        qi = qi_full
        if push is not None or stop_insert:
            # insert until the hand first comes within PUSH_STOP_M of a rack face (the last clear step is kept)
            # the stop is judged with the fingers open: release opens the hand at the stop
            hc = []
            for q in qi_full:
                qo = q.copy()
                qo[-7:] = opened
                hc.append(self._hand_rack(qo))
            k = next((i for i, h in enumerate(hc) if h < stop_m), len(hc))
            if k == 0:
                raise Unreachable('hand within stop clearance at the align posture')
            qi = qi_full[:k]
            u_stop = (k - 1) / (N_INSERT - 1)
            o_stop = (1 - u_stop) * o_align + u_stop * o_final
            self.report['stop_origin_x'] = round(float(o_stop[0]), 4)
        stages.append(('insert', INSERT_S * len(qi) / N_INSERT, qi, 'full'))
        # hand travel of the insert segment as sent (after any stop truncation): knots are evenly spaced in u up to o_stop
        self.report['insert_len_m'] = round(float(np.linalg.norm(o_stop - o_align)), 5)
        self.report['stop_hover'] = self._support(o_stop)

        base_q = qi[-1]
        if place:
            # 3b lower to contact: descend at the stop x and y until the bottom reaches the floor backstop
            # (floor + bbox half-height). The bench stops this segment early on the policy's own load signal.
            z_floor_c = self.floor_z + float(self.hi[1])
            lp = []
            for z in np.linspace(o_stop[2], z_floor_c, N_LOWER):
                lp.append(self._wrist_for_part(R_ins, np.array([o_stop[0], o_stop[1], z])))
            qlow = run('lower', lambda: self._ik_track(qi[-1], lp))
            stages.append(('lower', LOWER_S, qlow, 'full'))
            base_q = qlow[-1]
            o_stop = np.array([o_stop[0], o_stop[1], z_floor_c])
            o_final = np.array([o_final[0], o_final[1], z_floor_c])   # the setback is reached on the floor
            self.report['stop_contact'] = self._support(o_stop)

        opened_rel = None      # supported release: per-finger opening that breaks contact and keeps the rack clearance
        o_rest = None          # supported release: part origin at shelf contact after the set-down (None = no set-down)
        if SUPPORTED_RELEASE and not place and release_mode == 'open':
            # the supported release owns the retract (set-down, opening, lift, then retract): retract_reverse is overridden
            if retract_reverse:
                self.report['retract_reverse_overridden'] = True
            retract_reverse = False
            if push is not None:
                raise ValueError('TRIM_PLACE_SUPPORTED_RELEASE is defined for the push-free open release only (push=%r)' % (push,))
        if SUPPORTED_RELEASE and not place and release_mode == 'open':
            # 3c set-down onto the shelf (policy detects the support before the fingers open)
            qsd = run('set-down', lambda: self._set_down(base_q, R_ins, o_stop))
            stages.append(('set-down', SETDOWN_S, qsd, 'full'))
            if getattr(self, 'stop_after_setdown', False):
                raise SetDownDone(dict(stages=list(stages), R_ins=R_ins, o_stop=np.asarray(o_stop, float),
                                       z_c=float(self._last_z_c), opened=opened, base_q=np.asarray(base_q, float)))
            base_q = qsd[-1]
            o_rest = np.array([o_stop[0], o_stop[1], self._last_z_c], float)   # part origin at shelf contact (not overtravel)
            self.report['tau_w'] = np.round(self._part_weight_torque(base_q)[29:36], 4).tolist()
            _fing_sd = base_q[-7:].copy()
            _T_rest = np.eye(4)
            _T_rest[:3, :3], _T_rest[:3, 3] = R_ins, o_rest
            opened_rel = run('release opening', lambda: self._release_openings(base_q, _fing_sd, opened, part_T=_T_rest))

        # 4 release: fingers open at the stop posture; the arm is still.
        rel = []
        fing_now = base_q[-7:].copy()     # release opens from the posture actually held (squeezed)
        limp = bool(place and release_mode == 'limp')
        if limp:
            # limp release: fingers keep their posture (the bench ramps their gains to zero: passive), the wrist
            # is still for LIMP_HOLD_S, then the hand withdraws at LIMP_SPEED_M_S over LIMP_BACK_M
            if release_mode not in ('open', 'limp'):
                raise ValueError('release_mode must be open or limp')
            lq = []
            for u in np.linspace(0., 1., N_HOLD):
                q = base_q.copy()
                q[-7:] = fing_now
                lq.append(q)
            stages.append(('limp', LIMP_RAMP_S, lq, 'release'))
            stages.append(('hold', LIMP_HOLD_S, [base_q.copy() for _ in range(N_HOLD)], 'release'))
            rel = [base_q.copy()]
        elif place:
            # open_frac < 1: the release opens only this fraction of the way from the grip to the open posture
            rel_open = opened if float(open_frac) == 1.0 else fing_now + (opened - fing_now) * float(open_frac)
            # slow open over RELEASE_OPEN_S: index and middle first (u .0-.6), thumb last (u .5-1)
            # open_order 'simultaneous' opens all fingers together over the same span (comparison variant)
            if open_order not in ('thumb_last', 'simultaneous', 'index_last'):
                raise ValueError('open_order must be thumb_last, simultaneous or index_last')
            for u in np.linspace(0., 1., N_RELEASE):
                if open_order == 'thumb_last':
                    uf = np.array([min(1., max(0., (u - .5) / .5))] * 3 + [min(1., u / .6)] * 4)
                elif open_order == 'index_last':   # thumb first (u 0-.5), middle (.2-.6), index last (.5-1)
                    thumb = min(1., u / .5)
                    middle = min(1., max(0., (u - .2) / .4))
                    index = min(1., max(0., (u - .5) / .5))
                    uf = np.array([thumb] * 3 + [middle] * 2 + [index] * 2)
                else:
                    uf = np.full(7, u)
                q = base_q.copy()
                q[-7:] = fing_now + (rel_open - fing_now) * uf
                rel.append(q)
            stages.append(('release', RELEASE_OPEN_S, rel, 'release'))
            stages.append(('settle', SETTLE_S, [rel[-1]] * N_HOLD, 'free'))
        elif not limp:
            if opened_rel is not None:
                # supported release: each finger opens to its clearance-limited opening (thumb and middle may reach full)
                for u in np.linspace(0., 1., N_HOLD):
                    q = base_q.copy()
                    q[-7:] = fing_now + (opened_rel - fing_now) * u
                    rel.append(q)
            elif finger_open is None and release_order is None:
                rel_open = opened if float(open_frac) == 1.0 else fing_now + (opened - fing_now) * float(open_frac)
                for u in np.linspace(0., 1., N_HOLD):
                    q = base_q.copy()
                    q[-7:] = fing_now + (rel_open - fing_now) * u
                    rel.append(q)
            else:
                # joint order: thumb (0-2), middle (3-4), index (5-6), as InsertPlanner.arm.fingers
                if release_order not in (None, 'thumb_first'):
                    raise ValueError("release_order must be None or 'thumb_first'")
                fo = np.full(7, float(open_frac))
                if finger_open is not None:
                    th, mi, ix = [float(v) for v in finger_open]
                    if not all(0. <= v <= 1. for v in (th, mi, ix)):
                        raise ValueError('finger_open fractions must be in [0, 1]')
                    fo[0:3], fo[3:5], fo[5:7] = th, mi, ix
                rel_open = fing_now + (opened - fing_now) * fo
                for u in np.linspace(0., 1., N_HOLD):
                    q = base_q.copy()
                    if release_order == 'thumb_first':
                        uf = np.array([min(1., u / .5)] * 3 + [min(1., max(0., (u - .5) / .5))] * 4)
                    else:
                        uf = np.full(7, u)
                    q[-7:] = fing_now + (rel_open - fing_now) * uf
                    rel.append(q)
            stages.append(('release', RELEASE_S, rel, 'release'))

        st = {k: v for k, v in locals().items() if k != 'self'}
        st['_report'] = dict(self.report)
        st['_T'] = T_wrist_part
        st['_lever_part'] = float(self._lever_part)
        return st

    def bank_stages(self, stages):
        """Motor-order segments (name, seconds, angles, ff) for raw qpos stages (name, seconds, qs, profile), the same
        conversion plan() makes. A refusal names the stage in report['failure'] and is raised again."""
        out = []
        for name, seconds, qs, profile in stages:
            if profile == 'free':
                weights = [0.] * len(qs)
            elif profile == 'release':
                weights = list(self.mass * np.linspace(1., 0., len(qs)))
            else:
                weights = [self.mass] * len(qs)
            points = [self._part_pose(q)[:3, 3] + self._part_pose(q)[:3, :3] @ self.com
                      if w > 0 else None for q, w in zip(qs, weights)]
            try:
                angles, ff = self.arm.bank(np.asarray(qs), weights, points)
            except Unreachable as exc:
                self.report['failure'] = '%s: %s' % (name, exc)     # name the stage that refused
                raise
            out.append((name, seconds, angles, ff))
        return out

    def plan_setdown(self, q_hold, T_wrist_part, candidate, **kw):
        """DEVELOPMENT (bench set-down-only check): the insert prefix up to and including the supported set-down, with no
        release opening. Returns (segments, info); segments are (name, seconds, angles, ff) as plan() makes them.
        Raises Unreachable as the prefix does."""
        self.stop_after_setdown = True
        try:
            self._plan_prefix(q_hold=q_hold, T_wrist_part=T_wrist_part, candidate=candidate, **kw)
        except SetDownDone as exc:
            info = exc.info
        else:
            raise Unreachable('set-down-only plan returned without a set-down stage')
        finally:
            self.stop_after_setdown = False
        self.set_in_hand(T_wrist_part)
        # DEVELOPMENT (NOTES 39w C): the set-down end is gated on margin, in the same table as the other stages. The end is
        # the rest posture (fingers as planned, closed). Sign is already enforced by the stages; the margin slack is recorded,
        # and refused only when TRIM_SETDOWN_MARGIN_GATE is on (default off: sign-feasible plans carry the slack).
        rest = np.asarray(info['stages'][-1][2][-1], float)
        hb = {b: 1e3 * v for b, v in self._body_dists(rest, 'rack').items()}
        sl = {b: hb[b] - self._mg(b, 'rack') for b in hb}
        w = min(sl, key=sl.get)
        info['setdown_margin'] = dict(worst_body=w, slack_mm=round(sl[w], 2), rack_mm={b: round(v, 2) for b, v in hb.items()},
                                      margin_mm={b: round(self._mg(b, 'rack'), 2) for b in hb})
        if SETDOWN_MARGIN_GATE and sl[w] < 0.:
            msg = 'set-down end: hand-rack %.2f mm at %s, %.2f mm short of its margin' % (hb[w], w, -sl[w])
            self.report['failure'] = msg
            raise Unreachable(msg)
        out = self.bank_stages(info['stages'])
        info['segments'] = out
        return out, info

    def _plan_tail(self, st):
        """Retract, nudge and the rest of plan() from a prefix state. Each call works on a fresh copy of the state, so one prefix can serve several nudge options."""
        st = _copy_plan_state(st)
        self.report = dict(st['_report'])
        self.set_in_hand(st['_T'])
        self._lever_part = float(st['_lever_part'])     # the part lever of this state's prefix (NOTES 39l)
        R_ins = st['R_ins']
        base_q = st['base_q']
        fing_now = st['fing_now']
        hand_part_override_mm = st['hand_part_override_mm']
        limp = st['limp']
        o_final = st['o_final']
        o_stop = st['o_stop']
        opened = st['opened']
        place = st['place']
        push = st['push']
        retract_nudge_dir = st['retract_nudge_dir']
        retract_nudge_m = st['retract_nudge_m']
        retract_reverse = st['retract_reverse']
        run = st['run']
        shut = st['shut']
        stages = st['stages']
        stop_insert = st['stop_insert']
        t_al = st['t_al']
        t_end = st['t_end']
        walk_back_m = st['walk_back_m']
        qi = st['qi']
        rel = st['rel']
        # 5 retract: hand back -x, fingers open, no part load.
        o_rest = st.get('o_rest')
        o_rest = o_stop if o_rest is None else o_rest
        p_end, R_end = self._wrist_for_part(R_ins, o_rest)
        # a stopped insert leaves the hand near the mouth: back off the short distance (reach)
        back = LIMP_BACK_M if limp else (PUSH_BACK_M if (push is not None or stop_insert) else RETRACT_M)
        def retract():
            return [(p_end + np.array([-back * u, 0., 0.]), R_end) for u in np.linspace(0., 1., N_MOVE)]
        # the torso completes its sweep to the end posture during the retract (the stop may be earlier)
        ts = base_q[19:22].copy()
        torso_r = [ts + (t_end - ts) * u for u in np.linspace(0., 1., N_MOVE)]
        if retract_reverse and place:
            raise ValueError('retract_reverse is not defined with place (the track starts before the lowering)')
        if retract_nudge_m and float(retract_nudge_m) < 0:
            raise ValueError('retract_nudge_m must be >= 0 (the direction is taken from the plan, not reversed)')
        nudge_n = 0
        n_ret = None
        reversed_done = False
        fing_retract = None
        robust_on = bool(st.get('robust_on', False))
        if robust_on and push is None and not limp:
            # DEVELOPMENT (NOTES 39aw): the straight retreat search replaces the nudge and reversed-track retract
            qr, rrep = self._robust_retract(rel[-1], np.asarray(rel[-1][-7:], float).copy(), o_rest, R_ins, torso_r, opened=opened)
            self.report['release_robust'] = rrep
            stages.append(('retract', RETRACT_S, qr, 'free'))
            n_ret = len(qr)
        elif retract_reverse and push is None and not limp:
            # reverse the insert track: the same postures back to the align pose, with the release finger posture held
            # (the retract then retraces the path the hand inserted along, instead of a straight -x line)
            fing_rel = np.asarray(rel[-1][-7:], float).copy()
            if not retract_nudge_m:
                qr = []
                for q in reversed(qi):
                    q2 = np.asarray(q, float).copy()
                    q2[-7:] = fing_rel
                    qr.append(q2)
                stages.append(('retract', INSERT_S * len(qr) / N_INSERT, qr, 'free'))
            else:
                # small hand move away from the released part (direction from the plan's own hand-part closest pair at
                # the release posture, not from sim truth), then the reversed track solved by IK from the moved posture
                q_rel = np.asarray(base_q, float).copy()
                q_rel[-7:] = fing_rel
                p0, R0 = self._fk(q_rel)     # the hand must be at the release posture before the distance query
                dist_hp, pt_part, pt_hand, _g = self._pieces_dist(self.arm.d, self.hand_geoms, PART_QUERY_M, (o_stop, R_ins))
                # MuJoCo returns the closest-pair points with the normal pointing from the part piece to the hand when
                # the pair is apart, and the opposite way when they overlap; dividing by the signed distance fixes both
                if retract_nudge_dir is not None:
                    dv = np.asarray(retract_nudge_dir, float)
                    if dv.shape != (3,) or not np.all(np.isfinite(dv)) or np.linalg.norm(dv) < 1e-9:
                        raise ValueError('retract_nudge_dir must be a finite non-zero 3-vector, got %r' % (retract_nudge_dir,))
                    v = dv / np.linalg.norm(dv) * float(retract_nudge_m)
                else:
                    # _pieces_dist returns the query cap (PART_QUERY_M) with zero points when no pair is in range
                    if abs(dist_hp) < 1e-9 or dist_hp >= PART_QUERY_M - 1e-12:
                        raise ValueError('nudge: no hand-part closest pair in range; give retract_nudge_dir')
                    v = (np.asarray(pt_hand, float) - np.asarray(pt_part, float)) / dist_hp * float(retract_nudge_m)
                qn = run('nudge', lambda: self._ik_track(q_rel, [(p0 + v * u, R0) for u in np.linspace(0., 1., N_MOVE)]))
                for q in qn:
                    q[-7:] = fing_rel
                self.report['nudge_dir'] = np.round(v / np.linalg.norm(v), 4).tolist()
                self.report['nudge_mm'] = round(1e3 * float(np.linalg.norm(v)), 2)
                stages.append(('nudge', RETRACT_S * .5, qn, 'free'))
                nudge_n = len(qn)
                rev = list(reversed(qi))
                # the whole reversed track is offset by the nudge, so the first retract step does not undo it
                poses_r = [(pr + v, Rr) for pr, Rr in (self._fk(q) for q in rev)]
                torso_rv = [np.asarray(q[19:22], float) for q in rev]
                qr = run('retract', lambda: self._ik_track(qn[-1], poses_r, torso_rv))
                for q in qr:
                    q[-7:] = fing_rel
                stages.append(('retract', INSERT_S * len(qr) / N_INSERT, qr, 'free'))
        else:
            sup = st.get('opened_rel') is not None
            hold_open = st['opened_rel'] if sup else opened
            if RETRACT_REVERSED and sup and push is None and not limp:
                pose_rel = (o_rest, R_ins)
                qr, fing_retract, rrep = self._reversed_retract(stages, qi, fing_now, hold_open, pose_rel)
                self.report['retract_reversed'] = rrep
                reversed_done = True
            elif sup and push is None and not limp:
                # supported release: the hand first moves along the direction of increasing hand-to-part clearance
                # (gradient at the held-open posture, else +z), the smallest lift in the grid that keeps the hand off the
                # released part and the rack, then the -x retract at that height. Logged.
                qr = None
                qh = np.asarray(rel[-1], float).copy()
                qh[-7:] = hold_open
                pose_rel = (o_rest, R_ins)
                # rule check at the release posture: every hand body keeps its own rack margin (_margin_mm). A start posture
                # below a body's margin is a set-down failure (no relaxation)
                p_s, R_s = self._fk(qh)      # the lift starts at the actual release wrist (the set-down end, not o_rest)
                hb0 = {b: 1e3 * v for b, v in self._body_dists(qh, 'rack').items()}
                thr = (lambda b: 0.) if RELEASE_SWEPT else (lambda b: self._mg(b, 'rack'))   # swept: transient, no penetration
                if RELEASE_SWEPT:
                    pd0 = self._body_dists(qh, 'part', pose=pose_rel)
                    # 39ad amendment 1: with the start-depth rule the first sample is held to its body's threshold
                    neg = {b: 1e3 * v for b, v in pd0.items()
                           if v < (self._release_thr[b] if RELEASE_START_DEPTH else 0.)}
                    if neg:
                        msg = 'release posture: part penetration %.2f mm at %s (swept release)' % (min(neg.values()), min(neg, key=neg.get))
                        self.report['failure'] = msg
                        raise Unreachable(msg)
                viol = {b: v for b, v in hb0.items() if v < thr(b)}
                if viol:
                    b0 = min(viol, key=viol.get)
                    msg = ('set-down release: hand-rack %.2f mm at %s (its margin %.2f mm) at the release posture'
                           % (hb0[b0], b0, thr(b0)))
                    self.report['failure'] = msg
                    raise Unreachable(msg)
                def _clr(p):
                    return self._hand_part(self._solve_near(qh, p, R_s), pose_rel)
                dlt = 2e-3
                try:
                    gq = np.array([(_clr(p_s + dlt * e) - _clr(p_s - dlt * e)) / (2 * dlt) for e in np.eye(3)])
                except Unreachable:
                    gq = np.zeros(3)          # no gradient: +z is tried first
                gn = float(np.linalg.norm(gq))
                dirs = ([gq / gn] if gn > 1e-6 else []) + [np.array([0., 0., 1.])]
                if gn > 1e-6 and dirs[0][2] < 0.:
                    dirs = dirs[::-1]
                n_fixed = len(dirs)
                dirs = dirs + [u for u in _fib_dirs(RETRACT_DIRS_N) if u[2] >= RETRACT_DIR_MIN_Z]   # sampled retract directions
                scan = self.report.setdefault('retract_scan', [])
                for di, n_dir in enumerate(dirs):
                    grid = SHELF_LIFT_GRID_M if di < n_fixed else SAMPLED_LIFT_GRID_M
                    for L in grid:
                        up = n_dir * float(L)
                        poses_l = ([(p_s + up * u, R_s) for u in np.linspace(0., 1., N_MOVE)]
                                   + [(p_s + up - np.array([back * u, 0., 0.]), R_s) for u in np.linspace(0., 1., N_MOVE)])
                        try:
                            ql = self._ik_track(rel[-1], poses_l, [ts] * N_MOVE + torso_r)   # torso holds during the lift
                        except Unreachable:
                            scan.append(dict(dir=np.round(n_dir, 3).tolist(), mm=round(1e3 * float(L), 1), ik='fail', ok=False))
                            continue
                        for q in ql:
                            q[-7:] = hold_open
                        hp = min(1e3 * float(self._hand_part(q, pose_rel)) for q in ql)
                        hr = min(self._hand_rack(q) for q in ql)
                        if RELEASE_SWEPT:
                            ok, sw = self._swept_ok(ql, pose_rel)
                            scan_extra = sw
                            hp = sw['min_part_mm']; hr = sw['min_rack_mm'] * 1e-3
                        else:
                            ok = hp >= min(self._mg(b, 'part') for b in self._body_names()) and \
                                hr * 1e3 >= min(self._mg(b, 'rack') for b in self._body_names())   # necessary, whole-hand
                            scan_extra = {}
                        if ok and not RELEASE_SWEPT:
                            bp = {}; br = {}
                            for q in ql:
                                for b, v in self._body_dists(q, 'part', pose=pose_rel).items():
                                    bp[b] = min(bp.get(b, np.inf), 1e3 * v)
                                for b, v in self._body_dists(q, 'rack').items():
                                    br[b] = min(br.get(b, np.inf), 1e3 * v)
                            ok = all(bp[b] >= self._mg(b, 'part') and br[b] >= self._mg(b, 'rack') for b in bp)
                            hp = min(bp.values()); hr = min(br.values()) * 1e-3
                        scan.append(dict(dir=np.round(n_dir, 3).tolist(), mm=round(1e3 * float(L), 1),
                                         min_part_mm=round(hp, 2), min_rack_mm=round(1e3 * hr, 2), ok=bool(ok),
                                         **{k: v for k, v in scan_extra.items() if k not in ('min_part_mm', 'min_rack_mm')}))
                        if ok:
                            qr = ql
                            self.report['shelf_lift'] = dict(mm=round(1e3 * float(L), 1), dir=np.round(n_dir, 3).tolist(),
                                                            min_hand_part_mm=round(hp, 2), min_hand_rack_mm=round(1e3 * hr, 2))
                            break
                    if qr is not None:
                        break
                if qr is None:
                    msg = ('retract lift-to-clear: no lift in %s m (fixed) or %s m (sampled) along %d directions keeps the hand off '
                           'the part and rack' % (SHELF_LIFT_GRID_M, SAMPLED_LIFT_GRID_M, len(dirs)))
                    self.report['failure'] = msg
                    raise Unreachable(msg)
            else:
                qr = run('retract', lambda: self._ik_track(rel[-1], retract(), torso_r))
            if reversed_done:
                for q in qr:
                    q[-7:] = fing_retract
                # no step at the release-to-retract boundary: the release stage ends at the retract opening
                fn_ = np.asarray(fing_now, float)
                den_ = np.asarray(hold_open, float) - fn_
                ok_ = np.abs(den_) > 1e-9
                for nm_, _sec_, qs_, _pr_ in stages:
                    if nm_ == 'release':
                        for q in qs_:
                            frac_ = np.where(ok_, (np.asarray(q[-7:], float) - fn_) / np.where(ok_, den_, 1.), 0.)
                            q[-7:] = fn_ + frac_ * (np.asarray(fing_retract, float) - fn_)
            else:
                for q in qr:
                    q[-7:] = fing_now if limp else hold_open     # limp: the fingers stay passive, they are not opened
            stages.append(('retract', float(self.report['retract_reversed']['seconds']) if reversed_done else
                           (LIMP_BACK_M / LIMP_SPEED_M_S if limp else (RETRACT_S if push is None else RETRACT_S * .5)),
                           qr, 'free'))
            n_ret = len(qr)
            if sup and push is None and not reversed_done:
                # supported release: the hand is out of the slot once the retract ends, so the fingers open fully here
                qo = []
                for u in np.linspace(0., 1., N_HOLD):
                    q = qr[-1].copy()
                    q[-7:] = hold_open if RELEASE_SWEPT else hold_open + (opened - hold_open) * u   # swept: no re-closing
                    qo.append(q)
                stages.append(('open out', RELEASE_S, qo, 'free'))
                qr = np.asarray(qo)
        # part origin per posture, for stages after release. Limp: the fingers stay on the part by design, so the
        # released-part check is not applied to the withdraw (the rack and hand-rack checks still are)
        pose_of = {} if limp else {'retract': [o_rest] * (len(qr) if n_ret is None else n_ret)}
        if st.get('opened_rel') is not None and push is None and not limp and not reversed_done:
            pose_of['open out'] = [o_rest] * N_HOLD
        if not limp and retract_reverse and retract_nudge_m and push is None:
            pose_of['nudge'] = [o_stop] * nudge_n
        if place:
            pose_of['settle'] = [o_stop] * N_HOLD
        last = qr

        if walk_back_m is not None and float(walk_back_m) < 0:
            raise ValueError('walk_back_m must be >= 0')
        if walk_back_m and push is None and not limp:
            # back out along the slot axis (fingers open) until the hand clears the rack front, then the walk drops
            p0, R0 = self._fk(qr[-1])
            qb = run('clear rack', lambda: self._ik_track(qr[-1], [(p0 + np.array([-float(walk_back_m) * u, 0., 0.]), R0)
                                                                 for u in np.linspace(0., 1., N_MOVE)]))
            stages.append(('clear rack', RETRACT_S, qb, 'free'))
            pose_of['clear rack'] = [o_rest] * len(qb)   # o_rest = o_stop unless the supported set-down moved the part
            last = qb

        if push is not None:
            frac, dy, dz = float(push['frac']), float(push['dy']), float(push['dz'])
            if not 0 < frac <= 1:
                raise ValueError('push finger fraction must be in (0, 1]')
            fing = opened + (shut - opened) * frac
            # 6 push posture: close the hand to the push shape at the retracted wrist pose.
            pp = []
            for u in np.linspace(0., 1., N_HOLD):
                q = qr[-1].copy()
                q[-7:] = opened + (fing - opened) * u
                pp.append(q)
            stages.append(('push posture', RELEASE_S, pp, 'free'))
            pose_of['push posture'] = [o_stop] * len(pp)
            # 7 push: the wrist moves from the retracted pose to the setback target, offset (dy, dz).
            o_back = o_stop - np.array([back, 0., 0.])
            o_path = [(1 - u) * o_back + u * o_final for u in np.linspace(0., 1., N_PUSH)]
            def push_track():
                poses = []
                for o in o_path:
                    w, R = self._wrist_for_part(R_ins, o)
                    poses.append((w + np.array([0., dy, dz]), R))
                return poses
            qp = run('push', lambda: self._ik_track(pp[-1], push_track()))
            for q in qp:
                q[-7:] = fing
            # contact model: the leading hand geom (palm or fingers) pushes the part's gripped (-x) end face. The
            # part stays at the stop until a hand geom reaches it, then moves with the hand (smallest x that is not
            # penetrated), never behind the stop. The wrist-target origin is not used.
            px = [self._palm_origin(q, o_stop) for q in qp]
            # the push ends when the part reaches the setback (the hand is not driven further)
            reach = [x >= o_final[0] - PUSH_REACH_TOL_M for x in px]
            if not any(reach):
                self.report['push_reach_mm'] = round(1000 * float(px[-1] - o_final[0]), 2)
                self.report['failure'] = 'push short of the setback'
                raise Unreachable('push: part reaches x=%.3f, setback %.3f' % (px[-1], o_final[0]))
            kf = reach.index(True)
            qp, px = qp[:kf + 1], px[:kf + 1]
            stages.append(('push', PUSH_S * len(qp) / N_PUSH, qp, 'free'))
            pose_of['push'] = [np.array([x, o_stop[1], o_stop[2]]) for x in px]
            self.report['push_reach_mm'] = round(1000 * float(px[-1] - o_final[0]), 2)
            # 8 retract after the push, fingers open
            p_pe, R_pe = self._fk(qp[-1])
            def retract2():
                return [(p_pe + np.array([-PUSH_BACK_M * u, 0., 0.]), R_pe) for u in np.linspace(0., 1., N_MOVE)]
            qr2 = run('retract after push', lambda: self._ik_track(qp[-1], retract2()))
            for i, q in enumerate(qr2):
                v = min(1., i / max(1, N_HOLD - 1))      # ramp the fingers from the push posture to open
                q[-7:] = fing + (opened - fing) * v
            stages.append(('retract after push', RETRACT_S, qr2, 'free'))
            pose_of['retract after push'] = [pose_of['push'][-1]] * len(qr2)
            last = qr2

        # walk posture: wrist to a side-hanging pose, orientation kept.
        # the walk drop is the largest of WALK_DROPS_M that the arm can reach from the last posture
        p_now, R_now = self._fk(last[-1])
        qw, drop_used = None, None
        for drop in WALK_DROPS_M:
            goal = p_now + np.array([0., 0., -drop])
            try:
                qw = self._ik_track(last[-1], [(p_now + (goal - p_now) * u, R_now) for u in np.linspace(0., 1., N_MOVE)])
                drop_used = drop
                break
            except Unreachable:
                continue
        if qw is None:
            self.report['failure'] = 'walk posture: no reachable drop'
            raise Unreachable('walk posture: no reachable drop')
        self.report['walk_drop_m'] = drop_used
        walk_hand = st['opened_rel'] if (RELEASE_SWEPT and st.get('opened_rel') is not None) else opened   # swept: no jump
        if reversed_done:
            walk_hand = fing_retract          # the reversed retract leaves the fingers at its own opening
        for q in qw:
            q[-7:] = walk_hand
        stages.append(('walk posture', WALK_S, qw, 'free'))
        # the part's pose at the walk: where the last push left it, else where the release left it (the stop)
        walk_part = pose_of['retract after push'][-1] if push is not None else o_stop
        pose_of['walk posture'] = [walk_part] * len(qw)

        # per-segment plan-time clearances (part pose as the planner sees it at each step)
        out, rows = [], []
        for name, seconds, qs, profile in stages:
            if profile == 'free':
                weights = [0.] * len(qs)
            elif profile == 'release':
                weights = list(self.mass * np.linspace(1., 0., len(qs)))
            else:
                weights = [self.mass] * len(qs)
            points = [self._part_pose(q)[:3, 3] + self._part_pose(q)[:3, :3] @ self.com
                      if w > 0 else None for q, w in zip(qs, weights)]
            try:
                angles, ff = self.arm.bank(np.asarray(qs), weights, points)
            except Unreachable as exc:
                self.report['failure'] = '%s: %s' % (name, exc)
                raise
            out.append((name, seconds, angles, ff))
            origins = pose_of.get(name)
            rows.append(self._stage_row(name, qs, ff, profile,
                                        released=None if origins is None else [(o, R_ins) for o in origins]))
            if rows[-1].get('hand_part_min_mm') is not None and rows[-1]['hand_part_min_mm'] < 0 \
                    and name != 'push' and not (RETRACT_REVERSED and name == 'retract'):
                if hand_part_override_mm and rows[-1]['hand_part_min_mm'] >= -float(hand_part_override_mm):
                    self.report.setdefault('overrides', []).append(dict(stage=name, hand_part_min_mm=rows[-1]['hand_part_min_mm'],
                                                                        override_mm=float(hand_part_override_mm)))
                else:
                    self.report['failure'] = '%s: hand-part penetration %.2f mm' % (name, rows[-1]['hand_part_min_mm'])
                    raise Unreachable('%s: hand penetrates the released part by %.2f mm' % (name, -rows[-1]['hand_part_min_mm']))
        self.report['stages'] = rows
        # NOTES 39ad amendment 2 item 7: the set-down press (the part on the shelf by design) is intended contact; the
        # part-rack sign check accepts it down to the press depth in use (+0.1 mm), at the set-down and release stages only
        press_mm = 1e3 * (SETDOWN_PRELOAD_M if SETDOWN_PRELOAD_ON else SETDOWN_OVER_M) + 0.1
        press_on = RETRACT_REVERSED and any(nm == 'set-down' for nm, _s, _q, _p in stages)
        def _part_rack_bad(r):
            lim = -press_mm if (press_on and r.get('stage') in ('set-down', 'release')) else 0.
            return r['clear_rack_min_mm'] < lim
        if any(_part_rack_bad(r) for r in rows):
            self.report['failure'] = 'part-rack penetration'
            raise Unreachable('part-rack penetration along the plan')
        if min(r['hand_rack_min_mm'] for r in rows) < 0:
            self.report['failure'] = 'hand-rack penetration'
            raise Unreachable('hand-rack penetration along the plan')
        self.report['qpath'] = [np.asarray(q).tolist() for _, _, qs, _ in stages for q in qs]
        self.report['margin_min_rad'] = round(min(r['margin_min_rad'] for r in rows), 4)
        self.report['clear_rack_min_mm'] = min(r['clear_rack_min_mm'] for r in rows)
        self.report['hand_rack_min_mm'] = min(r['hand_rack_min_mm'] for r in rows)
        # offsets are judged on the stages the offset affects (insert to the stop, release, retract, push)
        self.report['push_hand_min_mm'] = min(r['hand_rack_min_mm'] for r in rows
                                              if r['stage'] in ('insert', 'release', 'retract', 'push posture', 'push'))
        self.report['clear_robot_min_mm'] = min(r['clear_robot_min_mm'] for r in rows if r['clear_robot_min_mm'] is not None)
        self.report['torque_ratio_max'] = round(max(r['torque_ratio_max'] for r in rows), 3)
        self.report['torso_align'] = t_al.round(4).tolist()
        self.report['torso_end'] = t_end.round(4).tolist()
        self.report['push'] = push
        self.report['stop_support'] = dict(hover=self.report.get('stop_hover'), contact=self.report.get('stop_contact'))
        return out

    def _robust_retract(self, q_rel, fing_rel, o_part, R_part, torso_r, opened=None):
        """DEVELOPMENT (NOTES 39aw, 39ax). Retreats from the release posture, fingers held at the release opening.
        The released part is at (o_part, R_part) at the estimate; case k places it at P_nom . inv(T_wp) . T_k, so the hand
        trajectory is fixed and the part is perturbed relative to the hand. Family A: straight wrist retreats. Family B:
        two-segment polylines (back then lift, lift then back). A candidate passes only if, for every case and sample, the
        hand-part distance is >= 0 and the hand-rack distance is >= 0, there is no hand self-collision, and the walk posture
        from the candidate end (the planner's _walk rule, fingers at the open posture) passes the same checks and has no
        non-floor contact (walk-aware, NOTES 39ax). Returns (samples, report)."""
        q_rel = np.asarray(q_rel, float).copy()
        q_rel[-7:] = fing_rel
        p0, R0 = self._fk(q_rel)
        T_inv = np.linalg.inv(np.asarray(self.T_wp, float))
        P_nom = np.eye(4)
        P_nom[:3, :3], P_nom[:3, 3] = R_part, o_part
        cases = []
        for name, T_k in robust_in_hand_cases(self.T_wp):
            Pk = P_nom @ T_inv @ T_k
            cases.append((name, (Pk[:3, 3].copy(), Pk[:3, :3].copy())))
        # the release posture itself is the first sample of every retreat: a penetration there rules out all retreats
        at_rel = {name: 1e3 * float(self._hand_part(q_rel, Pk)) for name, Pk in cases}
        bad = {k: v for k, v in at_rel.items() if v < 0.}
        if bad:
            k0 = min(bad, key=bad.get)
            msg = ('release posture penetrates the released part at case %s by %.2f mm (no retreat can start there)'
                   % (k0, -bad[k0]))
            self.report['failure'] = msg
            raise Unreachable(msg)
        rack_rel = 1e3 * float(self._hand_rack(q_rel))
        if rack_rel < 0.:
            msg = 'release posture: hand-rack %.2f mm (no retreat can start there)' % rack_rel
            self.report['failure'] = msg
            raise Unreachable(msg)
        opened = fing_rel if opened is None else np.asarray(opened, float)
        dirs = [np.array([-1., 0., 0.]), np.array([0., 0., 1.])] + \
               [u for u in _fib_dirs(RETRACT_DIRS_N) if u[2] >= RETRACT_DIR_MIN_Z]
        cands = [('straight', 'L%.0fmm d%s' % (1e3 * L, np.round(d, 2).tolist()), [p0, p0 + d * float(L)])
                 for L in ROBUST_LEN_M for d in dirs]
        for b_ in ROBUST_BACK_M:
            for h_ in ROBUST_LIFT_M:
                back = p0 + np.array([-float(b_), 0., 0.])
                cands.append(('back_lift', 'b%.0fmm h%.0fmm' % (1e3 * b_, 1e3 * h_),
                              [p0, back, back + np.array([0., 0., float(h_)])]))
                cands.append(('lift_back', 'b%.0fmm h%.0fmm' % (1e3 * b_, 1e3 * h_),
                              [p0, p0 + np.array([0., 0., float(h_)]), back + np.array([0., 0., float(h_)])]))
        rej = dict(ik=0, rack=0, self=0, part=0, walk=0)
        for fam, label, wps in cands:
            poses = [(wps[0], R0)]
            for w0, w1 in zip(wps[:-1], wps[1:]):
                poses += [(w0 + (w1 - w0) * u, R0) for u in np.linspace(0., 1., N_MOVE)[1:]]
            n = len(poses)
            torso = [torso_r[0] + (torso_r[-1] - torso_r[0]) * u for u in np.linspace(0., 1., n)]
            try:
                ql = self._ik_track(q_rel, poses, torso)
            except Unreachable:
                rej['ik'] += 1
                continue
            for q in ql:
                q[-7:] = fing_rel
            if min(self._hand_rack(q) for q in ql) < 0:
                rej['rack'] += 1
                continue
            if not all(self._self_free_q(q) for q in ql):
                rej['self'] += 1
                continue
            try:
                for q in ql:
                    self.arm.ff(q, 0.)                 # arm-link rack contact and load limits, as the retract bank checks
            except Unreachable:
                rej['self'] += 1
                continue
            if any(min(self._hand_part(q, Pk) for q in ql) < 0 for _k, Pk in cases):
                rej['part'] += 1
                continue
            try:
                qw, drop = self._walk(ql[-1], opened)
                for q in qw:
                    self.arm.ff(q, 0.)                 # no rack or self contact (raises)
            except Unreachable:
                rej['walk'] += 1
                continue
            if min(self._hand_rack(q) for q in qw) < 0 or not all(self._self_free_q(q) for q in qw) \
                    or any(min(self._hand_part(q, Pk) for q in qw) < 0 for _k, Pk in cases):
                rej['walk'] += 1
                continue
            part_min = {k: round(1e3 * min(self._hand_part(q, Pk) for q in ql), 2) for k, Pk in cases}
            rep = dict(family=fam, label=label, walk_drop_m=drop, rack_min_mm=round(1e3 * min(self._hand_rack(q) for q in ql), 2),
                       part_min_mm=part_min, rejected=dict(rej), n_cases=len(cases))
            return ql, rep
        msg = ('release robust: no retreat (straight %d, two-segment %d) passes the 7 in-hand cases and the walk posture '
               '(rejected %s)' % (len(ROBUST_LEN_M) * len(dirs), len(cands) - len(ROBUST_LEN_M) * len(dirs), rej))
        self.report['failure'] = msg
        raise Unreachable(msg)

    def _shelf(self, q, name='target_row1_shelf'):
        """World min and max corners (m) of a rack box geom at posture q (the rack is fixed; no part is used)."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        g = self.m.geom(name).id
        c, R = d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3)
        ctr, h = self.m.geom_aabb[g, :3], self.m.geom_aabb[g, 3:]
        C = np.array([c + R @ (ctr + np.array([sx, sy, sz]) * h)
                      for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        return C.min(0), C.max(0)

    def _set_down(self, q, R_ins, o):
        """Planned set-down: the wrist lowers the part along -z until its bottom meets the row-1 shelf top, then
        SETDOWN_OVER_M further (overtravel into the shelf), or SETDOWN_PRELOAD_M with TRIM_SETDOWN_PRELOAD. Raises Unreachable if the part footprint is not over the shelf."""
        lo_w, hi_w = self._shelf(q)
        fx = (float(o[0] + self.lo[0]), float(o[0] + self.hi[0]))
        fy = (float(o[1] - self.hi[2]), float(o[1] + self.hi[2]))
        if not (lo_w[0] <= fx[0] and fx[1] <= hi_w[0] and lo_w[1] <= fy[0] and fy[1] <= hi_w[1]):
            raise Unreachable('set-down: part footprint is not over the row-1 shelf')
        # contact height from the part pieces themselves (the bounding box bottom is not the lowest piece when tilted)
        z_c = self._shelf_contact_z(q, o)
        self._last_z_c = z_c
        over = SETDOWN_PRELOAD_M if SETDOWN_PRELOAD_ON else SETDOWN_OVER_M
        z_t = z_c - over
        self.report['set_down_dz_mm'] = round(1e3 * (float(o[2]) - z_t), 2)
        self.report['set_down_over_mm'] = round(1e3 * over, 2)
        if z_t >= float(o[2]):
            return [np.asarray(q, float).copy()]
        poses = [self._wrist_for_part(R_ins, np.array([o[0], o[1], z])) for z in np.linspace(o[2], z_t, N_SETDOWN)]
        qs = self._ik_track(q, poses)
        if np.max(np.abs(np.diff(qs, axis=0))) > .28:
            raise Unreachable('discontinuous set-down move')
        return qs

    def _shelf_contact_z(self, q, o):
        """Part origin height (m) at which the part pieces first touch the row-1 shelf, at the part pose of posture q
        with the origin lowered from o. Bisection on the piece-to-shelf distance; no IK."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        pose = self._part_pose(q)
        R = pose[:3, :3]
        g = [self.m.geom('target_row1_shelf').id]
        def dist(z):
            return self._pieces_dist(d, g, PART_QUERY_M, (np.array([o[0], o[1], z]), R))[0]
        hi, lo_z = float(o[2]), float(o[2]) - .15
        if dist(hi) <= 0.:
            raise Unreachable('set-down: part already touches the shelf')
        if dist(lo_z) > 0.:
            raise Unreachable('set-down: no shelf contact within 150 mm below the insert height')
        for _ in range(40):
            mid = .5 * (hi + lo_z)
            if dist(mid) > 0.:
                hi = mid
            else:
                lo_z = mid
        return lo_z

    def _finger_geoms(self, prefix):
        return [g for g in self.hand_geoms if self.m.body(self.m.geom_bodyid[g]).name.startswith(prefix)]

    def _release_openings(self, q_end, fing_now, opened, part_T=None):
        """Supported release (planned, from the CAD model and the part pose at the set-down end; no truth). For each finger
        group the opening is taken along the direction from the closed posture to the planned open posture, and may go past
        it up to the joint limits minus FINGER_LIMIT_MARGIN_RAD (logged). At each step every hand body of the group must keep its own
        part and rack margin (per-body margins, NOTES 39e), and there must be no hand self-collision. The chosen opening is the
        smallest that passes all three. A group with no passing opening fails the plan, logged with its maximum part
        distance. Other fingers are held closed while a group is tested. Returns the 7-joint opened posture (joint order)."""
        d = self.arm.d
        pose = self._part_pose(q_end) if part_T is None else np.asarray(part_T, float)   # part_T: the part at shelf contact
        R, o = pose[:3, :3], pose[:3, 3]
        self._release_thr = None
        if RELEASE_START_DEPTH:
            # 39ad amendment 1: per-body threshold = min(start depth, 0) - tolerance, from the closed posture at this pose
            q_s = np.asarray(q_end, float).copy()
            q_s[-7:] = fing_now
            s0 = self._body_dists(q_s, 'part', pose=(o, R))
            self._release_thr = {b: min(v, 0.) - START_DEPTH_TOL_M for b, v in s0.items()}
            self.report['release_start_depth_mm'] = {b.replace('right_hand_', ''): round(1e3 * v, 3) for b, v in s0.items()}
        b = len(q_end) - 7
        out = np.asarray(fing_now, float).copy()
        groups = {'thumb': (0, 3, 'right_hand_thumb'), 'middle': (3, 5, 'right_hand_middle'), 'index': (5, 7, 'right_hand_index')}
        lims = np.array([self.m.jnt_range[self.m.joint(n).id] for n in self.arm.fingers])
        self.report['release_open'] = {}
        failed = []
        for name, (j0, j1, prefix) in groups.items():
            geoms = self._finger_geoms(prefix)
            # largest scale along the open direction within the joint limits (less the margin)
            step = np.asarray(opened[j0:j1], float) - np.asarray(fing_now[j0:j1], float)
            f_max = np.inf
            for k, j in enumerate(range(j0, j1)):
                if abs(step[k]) < 1e-9:
                    continue
                lo_k, hi_k = lims[j]
                lim = (hi_k - FINGER_LIMIT_MARGIN_RAD) if step[k] > 0 else (lo_k + FINGER_LIMIT_MARGIN_RAD)
                f_max = min(f_max, (lim - fing_now[j]) / step[k])
            f_max = float(max(0., min(f_max, FINGER_OPEN_MAX_SCALE)))
            def posture(f):
                q = np.asarray(q_end, float).copy()
                q[b + j0:b + j1] = fing_now[j0:j1] + f * step
                return q
            def depth_bad(f):
                # 39ad amendment 1: any group body deeper than its threshold (only with RELEASE_START_DEPTH)
                dd_ = self._body_dists(posture(f), 'part', geoms=geoms, pose=(o, R))
                return any(v < self._release_thr[b] for b, v in dd_.items())
            def clear(f):
                # per body: the worst part and rack distance (mm) of the group's bodies, and whether every body meets its margin
                q = posture(f)
                pd_ = self._body_dists(q, 'part', geoms=geoms, pose=(o, R))
                rd_ = self._body_dists(q, 'rack', geoms=geoms)
                ok_b = all(1e3 * pd_[b] >= self._mg(b, 'part') and 1e3 * rd_[b] >= self._mg(b, 'rack') for b in pd_)  # noqa
                return 1e-3 * min(1e3 * v for v in pd_.values()), 1e-3 * min(1e3 * v for v in rd_.values()), ok_b
            def self_free(f):
                d.qpos[:] = posture(f)
                mj.mj_forward(self.m, d)
                for c in d.contact:
                    if c.dist > 0:
                        continue
                    bodies = {self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]}
                    names = {self.m.body(x).name for x in bodies}
                    if self.piece_set and (c.geom1 in self.piece_set or c.geom2 in self.piece_set):
                        continue
                    if all(n.startswith('right_') or n == 'right_wrist_yaw_link' for n in names) and len(names) > 1:
                        return False
                return True
            grid = np.linspace(0., f_max, int(round(f_max / .01)) + 1) if f_max > 0 else np.array([0.])
            if RELEASE_SWEPT:
                # dense ascending walk from closed (f = 0) to f_max; the largest f below the first penetrating point is taken
                grid = np.linspace(0., f_max, int(round(f_max / .01)) + 1) if f_max > 0 else np.array([0.])
            f_pass, max_part, samples = None, -np.inf, []
            for f in grid:
                part, rack, ok = clear(f)
                max_part = max(max_part, part)
                if RELEASE_SWEPT:
                    # transient: no penetration from closed to f (NOTES 39w B). The walk stops at the first penetrating grid
                    # point; f_pass is the largest opening below it.
                    pviol = depth_bad(f) if RELEASE_START_DEPTH else part < 0.
                    if pviol or rack < 0. or not self_free(f):
                        break
                    f_pass = float(f)
                    continue
                if ok and self_free(f):
                    f_pass = float(f)
                    break
            rec = dict(f_pass=f_pass, f_max_joint_limit=round(f_max, 4), part_max_mm=round(1e3 * max_part, 3))
            if f_pass is not None:
                part, rack, _ok = clear(f_pass)
                rec.update(part_mm=round(1e3 * part, 3), rack_mm=round(1e3 * rack, 3),
                           joints=np.round(posture(f_pass)[b + j0:b + j1], 4).tolist())
                out[j0:j1] = fing_now[j0:j1] + f_pass * step
            self.report['release_open'][name] = rec
            if f_pass is None:
                failed.append('%s (max part %.2f mm)' % (name, 1e3 * max_part))
        if failed:
            raise Unreachable('release: %s cannot break part contact within the per-body margins (joint limits)'
                              % (', '.join(failed),))
        return out

    def _self_free_q(self, q):
        """No hand self-collision at posture q (contacts between right-hand bodies, piece geoms excluded)."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_forward(self.m, d)
        for c in d.contact:
            if c.dist > 0:
                continue
            if self.piece_set and (c.geom1 in self.piece_set or c.geom2 in self.piece_set):
                continue
            names = {self.m.body(self.m.geom_bodyid[c.geom1]).name, self.m.body(self.m.geom_bodyid[c.geom2]).name}
            if all(n.startswith('right_') or n == 'right_wrist_yaw_link' for n in names) and len(names) > 1:
                return False
        return True

    def _reversed_retract(self, stages, qi, fing_now, hold_open, pose_rel):
        """DEVELOPMENT (NOTES 39ad amendment 2): the set-down and insert track reversed, with the fingers at the smallest common
        fraction u of the release opening that passes every sample: part distance >= min(start depth, 0) - tolerance per
        body, rack >= 0, no self-collision, and the end pose at the full per-body margins. u = 0 (no opening) is allowed.
        Returns (samples, fingers, report); on failure raises Unreachable naming the worst body, its distance against its
        limit, u and the path fraction (0 = set-down end, 1 = pre-insert pose)."""
        sd = [qs for name, _s, qs, _p in stages if name == 'set-down']
        if not sd or qi is None or len(qi) == 0:
            raise Unreachable('retract reversed: no set-down or insert track to reverse')
        if self._release_thr is None:
            raise ValueError('retract reversed: no starting depths (release opening not planned)')
        path = [np.asarray(q, float) for q in reversed(sd[0])] + [np.asarray(q, float) for q in reversed(qi)]
        n = len(path)
        seconds = SETDOWN_S * len(sd[0]) / N_SETDOWN + INSERT_S * len(qi) / N_INSERT   # mirrored duration of the two stages
        thr = self._release_thr
        worst_all = None
        for u in np.linspace(0., 1., 21):
            fing = np.asarray(fing_now, float) + u * (np.asarray(hold_open, float) - np.asarray(fing_now, float))
            samples = []
            for q in path:
                q2 = q.copy()
                q2[-7:] = fing
                samples.append(q2)
            # worst: (margin in m, kind, body, path fraction, distance mm or None, limit mm or None); self-collision ranks worst
            worst = None
            for k, q in enumerate(samples):
                frac = k / max(n - 1, 1)
                for b, v in self._body_dists(q, 'part', pose=pose_rel).items():
                    if worst is None or v - thr[b] < worst[0]:
                        worst = (v - thr[b], 'part start-depth', b, frac, 1e3 * v, 1e3 * thr[b])
                for b, v in self._body_dists(q, 'rack').items():
                    if worst is None or v < worst[0]:
                        worst = (v, 'rack', b, frac, 1e3 * v, 0.)
                if worst is None or worst[0] >= 0.:
                    if not self._self_free_q(q):
                        worst = (-1.0, 'self-collision', 'hand', frac, None, None)
            end = samples[-1]
            pd = self._body_dists(end, 'part', pose=pose_rel)
            rd = self._body_dists(end, 'rack')
            end_slack = min(min(1e3 * pd[b] - self._mg(b, 'part'), 1e3 * rd[b] - self._mg(b, 'rack')) for b in pd)
            if worst is None or worst[0] >= 0.:
                if end_slack >= 0.:
                    rep = dict(u=round(float(u), 2), samples=n, end_slack_mm=round(float(end_slack), 2),
                               seconds=round(float(seconds), 3))
                    return samples, fing, rep
                worst = (end_slack * 1e-3, 'end margin', 'end', 1.0, None, None)
            if worst_all is None or worst[0] > worst_all[0][0]:
                worst_all = (worst, round(float(u), 2))
        (m_, kind, body, frac, dist, lim), u_best = worst_all
        if dist is None:
            what = kind if kind != 'end margin' else 'end margin slack %.2f mm' % (1e3 * m_)
        else:
            what = '%s at %s, distance %.2f mm against its limit %.2f mm' % (kind, body, dist, lim)
        msg = ('retract reversed: no common opening keeps the reversed path clear; best u %.2f: %s, path fraction %.2f '
               '(0 = set-down end, 1 = pre-insert pose)' % (u_best, what, frac))
        self.report['failure'] = msg
        raise Unreachable(msg)

    def _swept_ok(self, ql, pose_rel):
        """DEVELOPMENT (NOTES 39w B, TRIM_RELEASE_SWEPT): acceptance of one lift-and-retract sweep ql (opened hand, released
        part at pose_rel). Every sample must be penetration-free against the released part and the rack (the closed-to-open
        and early-retract samples may sit 0.03 to 0.26 mm from the part, so no margin applies to them). The END pose must meet
        every body's full per-body margin (part and rack; the margins are unchanged). Also returns the largest drop of the
        sweep's minimum part distance between consecutive samples, logged as a diagnostic (a body closing again)."""
        part_s = np.array([1e3 * float(self._hand_part(q, pose_rel)) for q in ql])
        rack_s = np.array([1e3 * float(self._hand_rack(q)) for q in ql])
        ok = bool(np.all(part_s >= 0.) and np.all(rack_s >= 0.))
        if RELEASE_START_DEPTH:
            # 39ad amendment 1: no body deeper than its own starting depth minus tolerance (per sample, per body)
            thr = getattr(self, '_release_thr', None)
            if not thr:
                raise ValueError('TRIM_RELEASE_START_DEPTH: no starting depths (release opening not planned)')
            viol = any(any(v < thr[b] for b, v in self._body_dists(q, 'part', pose=pose_rel).items()) for q in ql)
            ok = (not viol) and bool(np.all(rack_s >= 0.))
        pd = {b: 1e3 * v for b, v in self._body_dists(ql[-1], 'part', pose=pose_rel).items()}
        rd = {b: 1e3 * v for b, v in self._body_dists(ql[-1], 'rack').items()}
        end_slack = {b: min(pd[b] - self._mg(b, 'part'), rd[b] - self._mg(b, 'rack')) for b in pd}
        worst = min(end_slack, key=end_slack.get) if end_slack else None
        ok = ok and worst is not None and end_slack[worst] >= 0.
        drop = float(np.max(-np.diff(part_s))) if len(part_s) > 1 else 0.
        info = dict(min_part_mm=round(float(part_s.min()), 2), min_rack_mm=round(float(rack_s.min()), 2),
                    end_slack_mm=round(float(end_slack[worst]), 2) if worst else None, end_worst_body=worst,
                    max_part_drop_mm=round(max(drop, 0.), 2))
        return ok, info

    def _part_weight_torque(self, q):
        """Arm motor torque of the part's weight at posture q (planned, CAD mass and CoM; no sensor)."""
        pose = self._part_pose(q)
        pt = pose[:3, 3] + pose[:3, :3] @ self.com
        return self.arm.ff(q, self.mass, pt) - self.arm.ff(q, 0.)

    def _support(self, o):
        """Stop report at part origin o: COM past the mouth edge (mm, + inside the mouth), bottom gap to the slot
        floor (mm), and the fraction of the footprint over the floor when the bottom is on the floor."""
        com_w = o + ROT_X_90 @ self.com
        bottom = float(o[2] + self.lo[1])                 # bottom face (CAD y-min maps to world z-min)
        gap = bottom - self.floor_z
        out = dict(com_inside_mm=round(1e3 * float(com_w[0] - self.mouth_x), 2),
                   com_y_m=round(float(com_w[1]), 4), com_z_m=round(float(com_w[2]), 4),
                   bottom_gap_mm=round(1e3 * gap, 2), origin=np.round(o, 4).tolist())
        if abs(gap) <= SUPPORT_TOL_MM * 1e-3:
            fx = (float(o[0] + self.lo[0]), float(o[0] + self.hi[0]))
            fy = (float(o[1] - self.hi[2]), float(o[1] + self.hi[2]))     # CAD z maps to world -y
            ox = max(0., min(fx[1], self.slot_xy[0][1]) - max(fx[0], self.slot_xy[0][0])) / (fx[1] - fx[0])
            oy = max(0., min(fy[1], self.slot_xy[1][1]) - max(fy[0], self.slot_xy[1][0])) / (fy[1] - fy[0])
            out['floor_support_frac'] = round(float(ox * oy), 3)
        else:
            out['floor_support_frac'] = 0.
        out['com_short'] = bool(out['com_inside_mm'] < 30.)
        return out

    def plan_nudge_search(self, q_hold, T_wrist_part, candidate, **plan_kw):
        """Development, default off. plan_waist_search over the retract nudge options (none, then NUDGE_DIRS at NUDGE_MAGS_M).
        Every option that plans passes the strict hand-part check (plan() raises on any penetration); the plan with the largest
        minimum hand-part clearance over its stages is kept. Raises Unreachable when no option plans; report['nudge_search']
        records each option's outcome. Gate pending."""
        for k in ('retract_nudge_m', 'retract_nudge_dir'):
            plan_kw.pop(k, None)
        options = [(0., None)] + [(m, np.asarray(d, float)) for d in NUDGE_DIRS for m in NUDGE_MAGS_M]
        best, best_clr, best_rep, best_opt = None, None, None, None
        tried = []
        first_fail = None
        for m, d in options:
            kw = dict(plan_kw, retract_nudge_m=m, retract_nudge_dir=d)
            try:
                segs = self.plan_waist_search(q_hold, T_wrist_part, candidate, **kw)
            except Unreachable as exc:
                tried.append(dict(nudge_m=m, nudge_dir=None if d is None else d.tolist(), failure=str(exc)[:160]))
                first_fail = first_fail or str(exc)
                continue
            rows = [r.get('hand_part_min_mm') for r in self.report.get('stages') or [] if r.get('hand_part_min_mm') is not None]
            clr = min(rows) if rows else None
            tried.append(dict(nudge_m=m, nudge_dir=None if d is None else d.tolist(), clearance_mm=clr))
            if clr is not None and (best_clr is None or clr > best_clr):
                best, best_clr, best_rep, best_opt = segs, clr, dict(self.report), (m, d)
        if best is None:
            self.report = dict(failure=first_fail, nudge_search=dict(chosen=None, tries=tried))
            raise Unreachable('nudge search: no nudge option plans (%d tried); first: %s' % (len(tried), first_fail))
        self.report = best_rep
        self.report['nudge_search'] = dict(chosen=dict(nudge_m=best_opt[0], nudge_dir=None if best_opt[1] is None else best_opt[1].tolist(),
                                                       clearance_mm=best_clr), tries=tried)
        return best

    def plan_push_search(self, q_hold, T_wrist_part, candidate, *, frac=PUSH_FRAC, dys=(-.02, -.01, 0., .01, .02),
                         dzs=(-.02, 0., .02), squeeze=0., raise_order='pitch', hold_fingers=None):
        """Push-variant plan with the wrist push offset (dy, dz) chosen by grid search.

        The offset that keeps the largest hand-to-rack clearance over the stop, release, retract and push
        segments is chosen among the feasible plans. Returns (segments, report, grid) where grid lists every tried offset."""
        best, grid = None, []
        for dy in dys:
            for dz in dzs:
                try:
                    segs = self.plan(q_hold, T_wrist_part, candidate, push=dict(frac=frac, dy=dy, dz=dz),
                                     squeeze=squeeze, raise_order=raise_order, hold_fingers=hold_fingers)
                except Unreachable as exc:
                    grid.append(dict(dy=dy, dz=dz, failure=str(exc)))
                    continue
                r = dict(self.report)
                grid.append(dict(dy=dy, dz=dz, hand_rack_min_mm=r['hand_rack_min_mm'], clear_rack_min_mm=r['clear_rack_min_mm']))
                if r['hand_rack_min_mm'] < PUSH_CLEAR_MIN_MM:
                    grid[-1]['failure'] = 'hand clearance below %.1f mm' % PUSH_CLEAR_MIN_MM
                    continue
                key = (r['push_hand_min_mm'], -abs(dy), -abs(dz))
                if best is None or key > best[0]:
                    best = (key, segs, r)
        if best is None:
            raise Unreachable('no push offset is feasible')
        self.report = best[2]
        return best[1], best[2], grid

    # ---- waist search (development, default off) ------------------------------------------
    def _waist_limits(self):
        """(lo, hi) of the three waist joints (qpos 19:22) from the robot model, shrunk by WAIST_MARGIN_RAD."""
        lo, hi = np.full(3, np.nan), np.full(3, np.nan)
        for j in range(self.m.njnt):
            adr = int(self.m.jnt_qposadr[j])
            if 19 <= adr <= 21 and self.m.jnt_limited[j]:
                lo[adr - 19], hi[adr - 19] = self.m.jnt_range[j]
        lo, hi = lo + WAIST_MARGIN_RAD, hi - WAIST_MARGIN_RAD
        if not (np.all(np.isfinite(lo)) and np.all(np.isfinite(hi)) and np.all(lo < hi)):
            raise ValueError('waist joints (qpos 19:22) need finite limits in the robot model')
        return lo, hi

    def _waist_grid(self, centre, offsets):
        """Waist triples centre + offset over the per-joint offset tuples (yaw, roll, pitch), clipped to the model's
        waist limits (with margin), duplicates dropped, in a fixed order (deterministic)."""
        lo, hi = self._waist_limits()
        out, seen = [], set()
        for dy in offsets[0]:
            for dr in offsets[1]:
                for dp in offsets[2]:
                    w = np.clip(np.asarray(centre, float) + np.array([dy, dr, dp]), lo, hi)
                    key = tuple(np.round(w, 6))
                    if key not in seen:
                        seen.add(key)
                        out.append(w)
        return out

    def _screen_track(self, q, poses, torso, max_step=None):
        """Cheap reachability screen: plain IK along the poses from q (no random-seed fallback), waist per pose.
        Returns the last posture, or None when a pose fails or (with max_step) a joint step exceeds max_step."""
        q = q.copy()
        for (p, R), t in zip(poses, torso):
            q[19:22] = t
            try:
                cand = self.arm.solve(q, p, R)
            except Unreachable:
                return None
            if max_step is not None and np.abs(cand[36:43] - q[36:43]).max() > max_step:
                return None
            q = cand
        return q

    def _waist_pairs(self, q_hold, T_wrist_part, candidate, plan_kw, t_al0, t_end0):
        """Screen of plan_waist_search: the ordered torso pairs (dist, torso_align, torso_end) and the screen lists.
        Independent of the retract nudge, so one screen serves every nudge option. Returns (pairs, ta_ref, te_ref,
        align_ok, end_ok)."""
        # screen. The posture and targets are those plan() uses (base, hold joints, in-hand transform, settings).
        self.set_in_hand(T_wrist_part)
        q0 = np.asarray(q_hold, float).copy()
        q0[:7] = self.base
        q0[-7:] = self.closed_posture(candidate)
        torso0 = q0[19:22].copy()
        ta_ref = torso0 if t_al0 is None else t_al0
        te_ref = ta_ref if t_end0 is None else t_end0
        place, lean = bool(plan_kw.get('place', False)), bool(plan_kw.get('lean_wall', False))
        y_lean = self.slot_xy[1][1] - float(self.hi[2]) - PARTNER_TARGET_MM * 1e-3 if (place and lean) else None
        o_align, o_final = self.targets(centre_com=place and not lean, y_override=y_lean)
        if plan_kw.get('insert_depth_m'):
            o_final = o_final + np.array([float(plan_kw['insert_depth_m']), 0., 0.])
        roll = float(plan_kw.get('part_roll_deg', 0.) or 0.)
        R_ins = ROT_X_90 if not roll else Rotation.from_rotvec([np.radians(roll), 0., 0.]).as_matrix() @ ROT_X_90
        pw_al, Rw_al = self._wrist_for_part(R_ins, o_align)
        Pw0, Rw0 = self._fk(q0)
        slerp_raise = plan_kw.get('raise_order', 'pitch') == 'slerp'
        if slerp_raise:
            sl = Slerp([0., 1.], Rotation.from_matrix([Rw0, Rw_al]))
        align_ok = []
        for ta in self._waist_grid(ta_ref, WAIST_ALIGN_OFFSETS):
            if slerp_raise:
                ss = [u * u * (3 - 2 * u) for u in np.linspace(0., 1., WAIST_SCREEN_RAISE_KNOTS)[1:]]
                poses = [((1 - s) * Pw0 + s * pw_al, sl(s).as_matrix()) for s in ss]
                torso = [(1 - s) * torso0 + s * ta for s in ss]
                qa = self._screen_track(q0, poses, torso, max_step=WAIST_SCREEN_STEP_RAD)
            else:
                qa = self._screen_track(q0, [(pw_al, Rw_al)], [ta])
            if qa is not None:
                align_ok.append((float(np.linalg.norm(ta - ta_ref)), ta, qa))
        align_ok.sort(key=lambda r: r[0])        # stable: grid order breaks ties
        # end screen: the insert's late poses, static IK per torso_end (seeds: the align posture of the nearest screened
        # torso_align, then the planner's fixed seeds). Independent of torso_align; the full plan checks the track.
        lo_a, hi_a = self.arm.ranges
        ins_poses = [self._wrist_for_part(R_ins, (1 - u) * o_align + u * o_final) for u in WAIST_SCREEN_INSERT_U]
        q_seed = align_ok[0][2] if align_ok else q0
        end_ok = []
        for te in (self._waist_grid(te_ref, WAIST_END_OFFSETS) if align_ok else []):
            good = True
            for p, R in ins_poses:
                hit = False
                for k in range(WAIST_SCREEN_SEEDS + 1):
                    q = q_seed.copy()
                    q[19:22] = te
                    if k:
                        q[36:43] = lo_a + (hi_a - lo_a) * self._seeds[k - 1]
                    try:
                        self.arm.solve(q, p, R)
                        hit = True
                        break
                    except Unreachable:
                        continue
                if not hit:
                    good = False
                    break
            if good:
                end_ok.append(te)
        pairs = [(d_al + float(np.linalg.norm(te - te_ref)), ta, te)
                 for d_al, ta, _ in align_ok[:WAIST_SCREEN_ALIGN_KEEP] for te in end_ok]
        pairs.sort(key=lambda r: r[0])
        if REACH_PAIR_ORDER:
            # DEVELOPMENT, default off (TRIM_PLACE_REACH_PAIR_ORDER=1): pairs the carry-start reach map recorded at the
            # nearest map cell go first; the screen order (stable) is kept within each group. Only the order changes.
            rec = set(recorded_pairs(self.base))
            pairs = sorted(pairs, key=lambda r: 0 if (tuple(np.round(r[1], 4)), tuple(np.round(r[2], 4))) in rec else 1)
        return pairs, ta_ref, te_ref, align_ok, end_ok

    def _nudge_options(self, st):
        """Retract nudge options for a prefix state, ordered by the separating normal at hand-open: the closest hand-part pair
        at the release posture (part at its stop pose), as plan() measures it. Best alignment first, then the larger nudge.
        Falls back to NUDGE_DIRS order when no pair is in range. The configured nudge comes first, the no-nudge option last.
        Returns (options, normal) with normal the rounded separating normal or None."""
        if st.get('opened_rel') is not None:
            return [(0., None)], None          # supported release: the retract is the lift search, no nudge options
        opts = [(m, np.asarray(d, float)) for d in NUDGE_DIRS for m in NUDGE_MAGS_M]
        normal = None
        rel = st.get('rel') or []
        if rel:
            q_rel = np.asarray(st['base_q'], float).copy()
            q_rel[-7:] = np.asarray(rel[-1][-7:], float)
            self._fk(q_rel)
            dist, pt_part, pt_hand, _g = self._pieces_dist(self.arm.d, self.hand_geoms, PART_QUERY_M, (st['o_stop'], st['R_ins']))
            if abs(dist) > 1e-9 and dist < PART_QUERY_M - 1e-12:
                normal = (np.asarray(pt_hand, float) - np.asarray(pt_part, float)) / dist
        if normal is not None:
            def key(o):
                m, d = o
                return (-float(np.dot(d / np.linalg.norm(d), normal)), -m)
            opts = sorted(opts, key=key)
        normal_rec = None if normal is None else np.round(normal, 4).tolist()
        cfg_m = float(st.get('retract_nudge_m') or 0.)
        head = []
        if cfg_m > 0 and st.get('retract_nudge_dir') is not None:
            # the configured nudge (plan()'s own default) is tried first, outside the normal ordering
            head = [(cfg_m, np.asarray(st['retract_nudge_dir'], float))]
        return head + opts + [(0., None)], normal_rec

    def plan_staged_search(self, q_hold, T_wrist_part, candidate, budget_s=ENGINE_PLAN_BUDGET_S, **plan_kw):
        """Development, default off. Engine-mode search: torso pairs in the waist-search order (configured first), one
        prefix per pair (insert and release), then the retract tail per nudge option in separating-normal order. Stops at
        the first strict pass. Raises Unreachable when no pair and nudge plans, or when budget_s is spent (the caller holds
        the part). Each prefix and tail is a full strict check. report['staged_search'] records the timings and tries."""
        import time
        t0 = SEARCH_CLOCK()
        # the arm's IK restarts stop at the search deadline (and at each prefix's share), so one prefix cannot overrun
        t0_deadline = DEADLINE_CLOCK() + float(budget_s)
        self.arm.deadline = t0_deadline
        # the configured retract nudge stays in the prefix state: _nudge_options tries it first
        t_al0 = None if self.torso_align is None else self.torso_align.copy()
        t_end0 = None if self.torso_end is None else self.torso_end.copy()
        tries = []
        stats = dict(prefixes=0, tails=0, prefix_s=0., tail_s=0., screen_s=0.)
        w0 = time.time()
        def over():
            # CPU-budget mode (planner-only): a wall backstop keeps every search under the 70 s sensor reply guard
            if PLAN_CPU_BUDGET and time.time() - w0 > WALL_BACKSTOP_S:
                return True
            return SEARCH_CLOCK() - t0 > float(budget_s)
        def refuse(msg):
            # every budget refusal keeps the diagnostics in the report (the tail's report is replaced by its own run)
            self.report['staged_search'] = dict(chosen=None, timing=stats, tries=tries)
            raise Unreachable(msg)
        try:
            if over():
                refuse('planning budget exceeded before the screen (%.1f s)' % (SEARCH_CLOCK() - t0))
            ts = SEARCH_CLOCK()
            self.arm.deadline = min(t0_deadline, DEADLINE_CLOCK() + float(budget_s) * PREFIX_SHARE)   # the screen's share
            screened, _ta_ref, _te_ref, _al, _en = self._waist_pairs(q_hold, T_wrist_part, candidate, plan_kw, t_al0, t_end0)
            stats['screen_s'] = round(SEARCH_CLOCK() - ts, 2)
            # DIAGNOSTIC (logging only): how far the screen got (align candidates kept, end candidates kept, screened pairs)
            stats['screen'] = dict(align_ok=len(_al), end_ok=len(_en), pairs=len(screened))
            pairs = [(t_al0, t_end0)] + [(ta, te) for _, ta, te in screened
                                          if not (t_al0 is not None and np.array_equal(ta, t_al0) and np.array_equal(te, t_end0))]
            for ta, te in pairs:
                if over():
                    refuse('planning budget exceeded (%.1f s, %d prefixes, %d tails)'
                                      % (SEARCH_CLOCK() - t0, stats['prefixes'], stats['tails']))
                self.torso_align, self.torso_end = ta, te
                tp0 = SEARCH_CLOCK()
                # each prefix may spend at most its share of the budget on IK restarts; the search deadline still bounds it
                self.arm.deadline = min(t0_deadline, DEADLINE_CLOCK() + float(budget_s) * PREFIX_SHARE)
                self.arm.last_residual = None
                try:
                    st = self._plan_prefix(q_hold=q_hold, T_wrist_part=T_wrist_part, candidate=candidate, **plan_kw)
                except Unreachable as exc:
                    stats['prefixes'] += 1; stats['prefix_s'] += SEARCH_CLOCK() - tp0
                    tries.append(dict(torso_align=None if ta is None else np.round(ta, 4).tolist(),
                                      torso_end=np.round(te, 4).tolist(), stage='prefix', failure=str(exc)[:140],
                                      wrist_residual=self.arm.last_residual))
                    if over():   # a restart-budget stop ends the search here, not at the next loop test
                        refuse('planning budget exceeded (%.1f s, %d prefixes, %d tails)'
                               % (SEARCH_CLOCK() - t0, stats['prefixes'], stats['tails']))
                    continue
                stats['prefixes'] += 1; stats['prefix_s'] += SEARCH_CLOCK() - tp0
                self.arm.deadline = t0_deadline
                opts, normal_rec = self._nudge_options(st)
                for m, d in opts:
                    if over():
                        refuse('planning budget exceeded (%.1f s, %d prefixes, %d tails)'
                                          % (SEARCH_CLOCK() - t0, stats['prefixes'], stats['tails']))
                    tt0 = SEARCH_CLOCK()
                    self.arm.last_residual = None
                    st2 = dict(st)
                    st2['retract_nudge_m'], st2['retract_nudge_dir'] = m, d
                    try:
                        segs = self._plan_tail(st2)
                    except Unreachable as exc:
                        stats['tails'] += 1; stats['tail_s'] += SEARCH_CLOCK() - tt0
                        tries.append(dict(torso_align=None if ta is None else np.round(ta, 4).tolist(),
                                          torso_end=np.round(te, 4).tolist(), nudge_m=m,
                                          nudge_dir=None if d is None else np.round(d, 4).tolist(), stage='tail',
                                          failure=str(exc)[:140], wrist_residual=self.arm.last_residual))
                        if over():
                            refuse('planning budget exceeded (%.1f s, %d prefixes, %d tails)'
                                   % (SEARCH_CLOCK() - t0, stats['prefixes'], stats['tails']))
                        continue
                    stats['tails'] += 1; stats['tail_s'] += SEARCH_CLOCK() - tt0
                    stats.update(total_s=round(SEARCH_CLOCK() - t0, 2), prefix_s=round(stats['prefix_s'], 2),
                                 tail_s=round(stats['tail_s'], 2))
                    if over():
                        # the budget is a bound on the whole call: a tail that ends past it is refused, not returned
                        refuse('planning budget exceeded (%.1f s, %d prefixes, %d tails)'
                                          % (SEARCH_CLOCK() - t0, stats['prefixes'], stats['tails']))
                    self.report['staged_search'] = dict(chosen=dict(torso_align=None if ta is None else np.round(ta, 4).tolist(),
                                                                    torso_end=np.round(te, 4).tolist(), nudge_m=m,
                                                                    nudge_dir=None if d is None else np.round(d, 4).tolist()),
                                                        timing=stats, tries=tries, normal=normal_rec)
                    return segs
            stats['total_s'] = round(SEARCH_CLOCK() - t0, 2)
            refuse('staged search: no pair and nudge plans (%d prefixes, %d tails, %.1f s)'
                              % (stats['prefixes'], stats['tails'], SEARCH_CLOCK() - t0))
        finally:
            self.torso_align, self.torso_end = t_al0, t_end0
            self.arm.deadline = None

    def plan_waist_search(self, q_hold, T_wrist_part, candidate, max_plans=WAIST_MAX_PLANS, **plan_kw):
        """Development, default off. plan() with the torso sweep (torso_align, torso_end) chosen per base estimate.

        Candidate 0 is the configured pair (torso_align, torso_end): when it plans, the result is exactly plan()'s.
        Otherwise waist triples within the robot model's waist limits (WAIST_MARGIN_RAD inside) are screened:
        torso_align by plain IK along coarse knots of the raise (the slerp raise path when raise_order is 'slerp', else
        the align pose only), torso_end by static IK at the insert's late poses (WAIST_SCREEN_INSERT_U). Screened pairs
        (the WAIST_SCREEN_ALIGN_KEEP torso_align nearest the configured one, times every screened torso_end) are tried in
        order of their joint-space distance from the configured pair, at most max_plans full plan() calls in all. A pair
        whose plan fails in the raise drops its torso_align (also a walk failure under retract_reverse, where the walk
        starts at torso_align; this may also drop a torso_align that would work with another torso_end). The configured
        torso_align is dropped the same way when the configured plan fails so. A non-Unreachable error of a search pair
        is recorded as a failed try; of the configured pair it is raised, as plan() raises it. Deterministic (fixed grids and seeds) and bounded. The full plan() is the only acceptance
        test. Returns the segments; report['waist_search'] records the tries. Raises Unreachable. Gate pending.
        """
        t_al0 = None if self.torso_align is None else self.torso_align.copy()
        t_end0 = None if self.torso_end is None else self.torso_end.copy()
        tries = []

        def attempt(ta, te, source):
            self.torso_align, self.torso_end = ta, te
            try:
                segs = self.plan(q_hold, T_wrist_part, candidate, **plan_kw)
            except Exception as exc:
                if source == 'configured' and not isinstance(exc, Unreachable):
                    raise                    # the configured pair behaves exactly as plan()
                tries.append(dict(source=source, torso_align=None if ta is None else np.round(ta, 4).tolist(),
                                  torso_end=None if te is None else np.round(te, 4).tolist(),
                                  failure=(self.report.get('failure') if isinstance(exc, Unreachable) else None)
                                  or '%s: %s' % (type(exc).__name__, exc)))
                return None
            tries.append(dict(source=source, torso_align=self.report['torso_align'], torso_end=self.report['torso_end'],
                              failure=None))
            return segs

        try:
            segs = attempt(t_al0, t_end0, 'configured')
            if segs is not None:
                self.report['waist_search'] = dict(chosen=0, tries=tries, screened_pairs=0)
                return segs
            first_failure = dict(self.report)
            first_failure['failure'] = first_failure.get('failure') or tries[0]['failure']

            def align_dead(fail):
                # failures that depend on torso_align only: the raise ends there; with retract_reverse the walk starts there
                fail = str(fail)
                return (fail.startswith(('raise trim', 'discontinuous raise', 'hand within stop clearance'))
                        or (fail.startswith('walk posture') and bool(plan_kw.get('retract_reverse'))))
            if max_plans <= 1:
                self.report = first_failure
                self.report['waist_search'] = dict(chosen=None, tries=tries, screened_pairs=0)
                raise Unreachable('waist search: max_plans %d; configured: %s' % (max_plans, first_failure['failure']))
            pairs, ta_ref, te_ref, align_ok, end_ok = self._waist_pairs(q_hold, T_wrist_part, candidate, plan_kw, t_al0, t_end0)
            dead_align = [ta_ref] if align_dead(tries[0]['failure']) else []
            for _, ta, te in pairs:
                if len(tries) >= max_plans:
                    break
                if any(np.array_equal(ta, d) for d in dead_align):
                    continue
                if np.array_equal(ta, ta_ref) and np.array_equal(te, te_ref):
                    continue     # the configured pair (as plan() resolves it), already tried
                segs = attempt(ta, te, 'search')
                if segs is not None:
                    self.report['waist_search'] = dict(chosen=len(tries) - 1, tries=tries, screened_pairs=len(pairs),
                                                       align_screened=len(align_ok), end_screened=len(end_ok))
                    return segs
                if align_dead(tries[-1]['failure']):
                    dead_align.append(ta)
            self.report = first_failure
            self.report['waist_search'] = dict(chosen=None, tries=tries, screened_pairs=len(pairs), align_screened=len(align_ok),
                                               end_screened=len(end_ok))
            raise Unreachable('waist search: no torso pair plans (%d tried, %d screened); configured: %s'
                              % (len(tries), len(pairs), first_failure['failure']))
        finally:
            self.torso_align, self.torso_end = t_al0, t_end0

    # ---- post-release push replan (plan_push_from / plan_after_push) ------------------------

    def _hand_closest(self, q, pose):
        """Closest hand geom to the part at world pose: (distance m, hand point, part point), world frame."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        dist, pt, h, _ = self._pieces_dist(d, self.hand_geoms, PUSH_QUERY_M, pose)
        return dist, h, pt
    def _hand_points(self, q):
        """World points of the hand collision geoms at posture q: mesh vertices, or a bounding cube for primitives."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        out = []
        for g in self.hand_geoms:
            R, p = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
            if self.m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
                mid = self.m.geom_dataid[g]
                adr, n = self.m.mesh_vertadr[mid], self.m.mesh_vertnum[mid]
                V = self.m.mesh_vert[adr:adr + n].astype(float)
            else:
                s = float(np.max(self.m.geom_size[g]))
                V = np.array([[sx, sy, sz] for sx in (-s, s) for sy in (-s, s) for sz in (-s, s)])
            out.append(V @ R.T + p)
        return np.vstack(out)

    def _leading_flatness(self, q):
        """Flatness of the hand's leading surface, from the hand geometry (not the part): the hand points within
        PUSH_LEAD_MM of the frontmost x are spread over a plane x = const; the spread of their y-z footprint (mm,
        sqrt of the determinant of the covariance) is large for a broad flat face and small for a fist's knuckles.
        Returns (flatness mm, number of leading points)."""
        P = self._hand_points(q)
        S = P[P[:, 0] >= P[:, 0].max() - PUSH_LEAD_M]
        if len(S) < 3:
            return 0., int(len(S))
        cov = np.cov((S[:, 1:] * 1e3).T)
        return float(np.sqrt(max(float(np.linalg.det(cov)), 0.))), int(len(S))

    def part_rack_detail(self, q, pose):
        """Planning-copy diagnostic: the nearest rack geom to the part at pose (name, distance in mm)."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        dist, _, _, g = self._pieces_dist(d, self.rack_geoms, PUSH_QUERY_M, pose)
        if g < 0:                                    # no rack geom within PUSH_QUERY_M
            return dict(geom=None, dist_mm=round(1e3 * dist, 2))
        return dict(geom=self.m.geom(g).name or self.m.body(self.m.geom_bodyid[g]).name, dist_mm=round(1e3 * dist, 2))
    def _push_shift(self, q, pose, dx_prev):
        """Part shift along +x: the smallest dx >= dx_prev at which no hand geom penetrates the part (the leading hand
        geom pushes it). The part never moves backward."""
        p0, R0 = pose

        def clear(dx):
            return self._part_dist(q, (p0 + np.array([dx, 0., 0.]), R0), self.hand_geoms) >= 0.
        if clear(dx_prev):
            return dx_prev
        lo, hi = dx_prev, dx_prev + PUSH_MAX_M
        if not clear(hi):
            raise Unreachable('push: hand cannot clear the part within %.2f m' % PUSH_MAX_M)
        for _ in range(30):
            mid = .5 * (lo + hi)
            if clear(mid):
                hi = mid
            else:
                lo = mid
        return hi

    def _hand_clearance(self, qs, pose):
        """Minimum hand-to-rack and hand-to-part clearance (mm) over a posture path, part at pose (p, R)."""
        rack = min(1e3 * self._hand_rack(q) for q in qs)
        part = min(1e3 * self._hand_part(q, pose) for q in qs)
        return rack, part

    def _pre_contact(self, q0, fingers, pitch_deg, R_w0, p_w0, pose, target, face):
        """Pre-contact wrist pose for one hand shape (fingers, wrist pitch about world y). The shape's closest hand point
        to the part is driven to `target` (PUSH_STANDOFF_M behind the trailing end-face centre); the surface normal from
        the hand to the part is scored against +x (1.0 = a flat face presented squarely to the part)."""
        R_w = _rot_y_world(np.radians(pitch_deg)) @ R_w0
        q = q0.copy()
        q[-7:] = fingers
        p_w = np.asarray(p_w0, float).copy()
        for _ in range(8):
            q = self._solve_near(q, p_w, R_w)
            _, h, _ = self._hand_closest(q, pose)
            p_w = p_w + (target - h)
        q = self._solve_near(q, p_w, R_w)
        dist, h, pt = self._hand_closest(q, pose)
        miss = float(np.linalg.norm(target - h))
        if miss > PUSH_LOCK_TOL_M:
            raise Unreachable('pre-contact point misses its target by %.1f mm' % (1e3 * miss))
        if abs(dist - PUSH_STANDOFF_M) > 3e-3:
            raise Unreachable('pre-contact clearance %.1f mm, not %.0f mm' % (1e3 * dist, 1e3 * PUSH_STANDOFF_M))
        if pt[0] > face['centre'][0] + 5e-3:
            raise Unreachable('nearest part point is not on the trailing end')
        u = (pt - h) / max(dist, 1e-9)
        flat, n_lead = self._leading_flatness(q)
        return dict(score=round(flat, 3), q=q, p_w=p_w, R_w=R_w, fingers=np.asarray(fingers, float),
                    dist_mm=round(1e3 * dist, 2), lead_points=n_lead, normal_hand_to_part=np.round(u, 3).tolist())

    def _approach(self, q0, opt, pose):
        """Approach to the pre-contact pose from the measured posture: back off in -x by ext (the smallest that clears),
        move laterally at that x to the pre-contact y and z (the shape reorients on this leg), then straight +x. Every
        waypoint keeps PUSH_CLEAR_MM to the rack and to the part. Raises Unreachable."""
        p_w0, R_w0 = self._fk(q0)
        p_B, R_B = opt['p_w'], opt['R_w']
        qf = np.asarray(q0, float).copy()
        qf[-7:] = opt['fingers']
        last = 'no back-off reaches the pre-contact pose'
        for ext in PUSH_EXT_M:
            p_A = p_w0 - ext * X_AXIS
            if p_A[0] > p_B[0] - .01:
                continue
            p_A1 = np.array([p_A[0], p_B[1], p_B[2]])
            legs = []
            if ext > 0:
                legs.append(_lerp_poses(p_w0, R_w0, p_A, R_w0, _steps(ext)))
            legs.append(_lerp_poses(p_A, R_w0, p_A1, R_B, _steps(np.linalg.norm(p_A1 - p_A))))
            legs.append(_lerp_poses(p_A1, R_B, p_B, R_B, _steps(np.linalg.norm(p_B - p_A1))))
            poses = [pz for leg in legs for pz in leg]
            length = float(sum(np.linalg.norm(b[0] - a[0]) for a, b in zip(poses[:-1], poses[1:])))
            try:
                qs = self._ik_track(qf, poses)
            except Unreachable as exc:
                last = str(exc)
                continue
            rack, part = self._hand_clearance(qs, pose)
            if rack < PUSH_CLEAR_MM or part < PUSH_CLEAR_MM:
                last = 'ext %.0f mm: clearance rack %.1f mm, part %.1f mm' % (1e3 * ext, rack, part)
                continue
            return dict(qs=qs, ext_mm=round(1e3 * ext, 1), rack_min_mm=round(rack, 2), part_min_mm=round(part, 2),
                        length_m=round(length, 4))
        raise Unreachable('approach: ' + last)

    def _push(self, opt, pose, face):
        """Contact-driven push: the wrist moves +x from the pre-contact pose. The part shifts by the smallest amount no
        hand geom penetrates, never backward, until its trailing end reaches setback + overtravel (measured on the
        part's own end, as place_eval scores it). Raises Unreachable if the wrist runs out of travel first."""
        target_end = self.mouth_x + PUSH_SETBACK_M + PUSH_OVERTRAVEL_M
        s_max = PUSH_STANDOFF_M + (target_end - face['x_min']) + .03
        q, dx, s = np.asarray(opt['q'], float).copy(), 0., 0.
        qs, dxs = [q.copy()], [0.]
        while True:
            s += PUSH_DS_M
            if s > s_max:
                raise Unreachable('push: trailing end stops at %.1f mm, target %.1f mm'
                                  % (1e3 * (face['x_min'] + dx), 1e3 * target_end))
            q_new = self._solve_near(q, opt['p_w'] + s * X_AXIS, opt['R_w'])
            if np.abs(q_new[36:43] - q[36:43]).max() > .28:
                raise Unreachable('push: discontinuous posture at wrist travel %.3f m' % s)
            q = q_new
            dx = self._push_shift(q, pose, dx)
            qs.append(q.copy())
            dxs.append(dx)
            if face['x_min'] + dx >= target_end:
                break
        return dict(qs=qs, dxs=dxs, travel_m=round(s, 4), end_mm=round(1e3 * (face['x_min'] + dx), 2))

    def _walk(self, last_q, fingers):
        """Walk posture from the last posture: the largest WALK_DROPS_M drop the arm reaches (orientation kept)."""
        p_now, R_now = self._fk(last_q)
        for drop in WALK_DROPS_M:
            goal = p_now + np.array([0., 0., -drop])
            try:
                qw = self._ik_track(last_q, [(p_now + (goal - p_now) * u, R_now) for u in np.linspace(0., 1., N_MOVE)])
            except Unreachable:
                continue
            for q in qw:
                q[-7:] = fingers
            return qw, drop
        raise Unreachable('walk posture: no reachable drop')

    def _bank_rows(self, stages):
        """Arm feedforward and clearance rows for [(name, seconds, qs, released)]. The part lies on the floor in these
        stages (no part weight in the arm); released is a list of (p, R) part poses, one per posture."""
        out, rows = [], []
        for name, seconds, qs, released in stages:
            angles, ff = self.arm.bank(np.asarray(qs), [0.] * len(qs), [None] * len(qs))
            out.append((name, seconds, angles, ff))
            rows.append(self._stage_row(name, qs, ff, 'free', released=released))
        return out, rows

    def plan_push_from(self, q_now, T_part, candidate):
        """Post-release push replan from a measured part pose (T_part: 4x4 world pose of the part origin and rotation).

        Segments (name, seconds, angles, ff): push posture (fingers to the chosen shape), push approach (back off, lateral,
        then +x to the pre-contact pose), push (contact-driven, peak PUSH_SPEED_M_S). The retract and the walk come from
        plan_after_push, planned from the measured posture after this push ends, early or not.

        Hand shape, chosen in the planning copy: the fist (library close posture, wrist as is) against the palm (fingers
        open, wrist pitch searched). Each is scored by the flatness of the hand's own leading surface (_leading_flatness,
        from the hand geometry); the flattest is tried first, and the approach must clear the rack and the part.
        The trailing end is the -x end cap of the CAD (a small tab; the cap centre is off the part's mid-height).
        Raises Unreachable. T_part is the caller's estimate: no truth here."""
        T = np.asarray(T_part, float)
        pose = (T[:3, 3].copy(), T[:3, :3].copy())
        face = end_face(self.hull_V, *pose, patch=self.patch)
        opened = self.arm.fingers_q(candidate['open'])
        shut = self.closed_posture(candidate)
        q0 = np.asarray(q_now, float).copy()
        q0[:7] = self.base
        q0[-7:] = opened
        if self.patch is None:
            raise Unreachable('no broad -x CAD patch at COM height: refusing the tab fallback')
        p_w0, R_w0 = self._fk(q0)
        # whole-part gate first: a hanging part is the informative refusal
        zlow = float((self.hull_V @ pose[1].T + pose[0])[:, 2].min() - self.floor_z)
        if zlow < -PUSH_REST_M:
            raise Unreachable('part hangs %.1f mm below the floor top (whole part, measured)' % (-1e3 * zlow))
        near = self.part_rack_detail(q0, pose)
        if near['dist_mm'] < 0:
            # fail closed: the planning copy already overlaps the rack at the measured pose, so no push is planned
            raise Unreachable('measured part pose overlaps the rack (%s, %.1f mm, planning copy)'
                              % (near['geom'], near['dist_mm']))
        target = pre_contact_target(face['centre'])
        table, opts = [], []
        for shape, fingers, pitches in (('fist', shut, (0.,)), ('palm', opened, PUSH_PITCHES_DEG)):
            for pitch in pitches:
                try:
                    o = self._pre_contact(q0, fingers, pitch, R_w0, p_w0, pose, target, face)
                except Unreachable as exc:
                    table.append(dict(shape=shape, pitch_deg=pitch, failure=str(exc)))
                    continue
                o.update(shape=shape, pitch_deg=pitch)
                opts.append(o)
                table.append(dict(shape=shape, pitch_deg=pitch, flatness_mm=o['score'], lead_points=o['lead_points'],
                                  dist_mm=o['dist_mm'], normal_hand_to_part=o['normal_hand_to_part']))
        chosen, approach_fail = None, []
        for o in sorted(opts, key=lambda o: -o['score']):     # flattest first
            try:
                ap = self._approach(q0, o, pose)
            except Unreachable as exc:
                approach_fail.append(dict(shape=o['shape'], pitch_deg=o['pitch_deg'], failure=str(exc)))
                continue
            chosen = (o, ap)
            break
        if chosen is None:
            raise Unreachable('no hand shape reaches the pre-contact pose clear of the rack and part')
        o, ap = chosen
        pu = self._push(o, pose, face)
        fing = o['fingers']
        pp = []
        for u in np.linspace(0., 1., N_HOLD):
            q = q0.copy()
            q[-7:] = opened + (fing - opened) * u
            pp.append(q)
        qa = [q.copy() for q in ap['qs']]
        for q in qa:
            q[-7:] = fing
        qp = [q.copy() for q in pu['qs']]
        for q in qp:
            q[-7:] = fing
        stages = [
            ('push posture', RELEASE_S, pp, [pose] * len(pp)),
            ('push approach', max(RELEASE_S, 1.5 * ap['length_m'] / PUSH_SPEED_M_S), qa, [pose] * len(qa)),
            ('push', 1.5 * pu['travel_m'] / PUSH_SPEED_M_S, qp,
             [(pose[0] + dx * X_AXIS, pose[1]) for dx in pu['dxs']]),
        ]
        out, rows = self._bank_rows(stages)
        by = {r['stage']: r for r in rows}
        gate = dict(approach_ok=min(by['push posture']['hand_part_min_mm'], by['push approach']['hand_part_min_mm']) >= PUSH_CLEAR_MM
                    and min(by['push posture']['hand_rack_min_mm'], by['push approach']['hand_rack_min_mm']) >= PUSH_CLEAR_MM,
                    push_no_penetration=by['push']['hand_part_min_mm'] >= -.5 and by['push']['hand_rack_min_mm'] >= 0.,
                    part_rack_ok=min(r['clear_rack_min_mm'] for r in rows) >= 0.)
        failed = [k for k, v in gate.items() if not v]
        if failed:      # enforced: a plan that fails its own gates is not commanded
            raise Unreachable('push plan fails its gates: %s' % ', '.join(failed))
        rep = dict(push_mode='replan', slot=self.slot, face_centre=np.round(face['centre'], 4).tolist(),
                   face_normal=np.round(face['normal'], 3).tolist(), part_x_min_mm=round(1e3 * face['x_min'], 2),
                   face_vertices=face['n_vertices'], shape=o['shape'], pitch_deg=o['pitch_deg'], score=o['score'],
                   rack_nearest=near,
                   shape_table=table, approach_fail=approach_fail, approach_ext_mm=ap['ext_mm'],
                   approach_length_m=ap['length_m'], push_travel_m=pu['travel_m'], push_end_mm=pu['end_mm'],
                   setback_target_mm=round(1e3 * PUSH_SETBACK_M, 2), overtravel_mm=round(1e3 * PUSH_OVERTRAVEL_M, 2),
                   fingers=np.round(fing, 4).tolist(), gate=gate, stages=[{k: v for k, v in r.items()} for r in rows])
        self.report = rep
        return out, rep

    def plan_separate(self, q_now, T_part, candidate, lift_m=SEPARATE_LIFT_M):
        """Release separation: after the fingers open, the wrist lifts lift_m along the direction of increasing
        hand-to-part clearance (central-difference gradient; world +z when there is no gradient or it fails), with the
        fingers open and the part held where it was released. Clears the pads that stay on the part before any -x motion. Returns
        (segments, report). Raises Unreachable."""
        T = np.asarray(T_part, float)
        pose = (T[:3, 3].copy(), T[:3, :3].copy())
        opened = self.arm.fingers_q(candidate['open'])
        q = np.asarray(q_now, float).copy()
        q[:7] = self.base
        q[-7:] = opened
        p0, R0 = self._fk(q)
        # direction of increasing hand-to-part clearance: central differences of the closest hand-part distance over
        # the wrist position (each sample re-solved by IK). Falls back to +z when there is no gradient (no contact).
        def clearance_at(p):
            return self._hand_part(self._solve_near(q, p, R0), pose)
        delta = 2e-3
        grad = np.array([(clearance_at(p0 + delta * e) - clearance_at(p0 - delta * e)) / (2 * delta) for e in np.eye(3)])
        g_norm = float(np.linalg.norm(grad))
        start_part = 1e3 * float(self._hand_part(q, pose))
        # try the gradient direction first, then straight up (+z); the gradient may be sideways or down when the
        # pads are pinched on opposite faces of a rib, so the +z fallback is always tried before failing.
        dirs = ([grad / g_norm] if g_norm > 1e-6 else []) + [np.array([0., 0., 1.])]
        if g_norm > 1e-6 and dirs[0][2] < 0.:
            dirs = dirs[::-1]                        # never a downward lift first
        fails = []
        for n_dir in dirs:
            poses = [(p0 + lift_m * u * n_dir, R0) for u in np.linspace(0., 1., N_MOVE)]
            qs = self._ik_track(q, poses)
            for qq in qs:
                qq[-7:] = opened
            rack, part = self._hand_clearance(qs, pose)
            # fail closed: the lift must clear the rack, and must not press the part deeper than at the start
            # (the pads may already touch the part when the fingers open; the end must not be inside it)
            end_part = 1e3 * float(self._hand_part(qs[-1], pose))
            if rack >= PUSH_CLEAR_MM and part >= min(0., start_part) and end_part >= 0.:
                break
            fails.append('dir %s: rack %.1f mm, part %.1f mm, end part %.1f mm' % (np.round(n_dir, 3).tolist(), rack, part, end_part))
        else:
            raise Unreachable('separation lift refused: ' + '; '.join(fails))
        out, rows = self._bank_rows([('separate', max(RELEASE_S, 1.5 * lift_m / PUSH_SPEED_M_S), qs, [pose] * len(qs))])
        return out, dict(lift_mm=round(1e3 * lift_m, 1), direction=np.round(n_dir, 3).tolist(),
                         gradient_norm_mm_per_m=round(1e3 * g_norm, 3),
                         clearance_gradient_mm_per_m=np.round(grad, 3).tolist(),
                         rack_min_mm=round(rack, 2), part_min_mm=round(part, 2),
                         stages=[{k: v for k, v in r.items()} for r in rows])

    def plan_after_push(self, q_now, T_part, candidate, fingers):
        """Retract 50 mm in -x (fingers opened from the push shape, lengthened in 10 mm steps while the hand is too close
        to the rack), then the walk posture. Planned from the measured posture and the measured part pose after the
        push. Returns (segments, report). Raises Unreachable."""
        T = np.asarray(T_part, float)
        pose = (T[:3, 3].copy(), T[:3, :3].copy())
        opened = self.arm.fingers_q(candidate['open'])
        fing = np.asarray(fingers, float)
        q = np.asarray(q_now, float).copy()
        q[:7] = self.base
        p0, R0 = self._fk(q)
        back, last_rack, last_part = PUSH_AWAY_M, None, None
        start_part = 1e3 * self._hand_part(q, pose)     # the hand may start in contact with the part (push end)
        start_rack = 1e3 * self._hand_rack(q)           # and may start close to the rack: no retract may close it
        while True:
            qf = q.copy()
            qf[-7:] = fing
            qr = self._ik_track(qf, [(p0 - back * u * X_AXIS, R0) for u in np.linspace(0., 1., N_MOVE)])
            for i, qq in enumerate(qr):
                v = min(1., i / max(1, N_HOLD - 1))
                qq[-7:] = fing + (opened - fing) * v
            last_rack, last_part = self._hand_clearance(qr, pose)
            # the retract must not press deeper into the part than it starts; rack clearance is required throughout
            if last_rack >= min(PUSH_CLEAR_MM, start_rack) and last_part >= min(-.5, start_part):
                break
            back += .01
            if back > PUSH_AWAY_MAX_M + 1e-9:
                raise Unreachable('retract after push: hand clearance %.1f mm (rack), %.1f mm (part)'
                                  % (last_rack, last_part))
        qw, drop = self._walk(qr[-1], opened)
        stages = [('retract after push', max(RETRACT_S, 1.5 * back / PUSH_SPEED_M_S), qr, [pose] * len(qr)),
                  ('walk posture', WALK_S, qw, [pose] * len(qw))]
        out, rows = self._bank_rows(stages)
        rep = dict(back_mm=round(1e3 * back, 1), retract_rack_min_mm=round(last_rack, 2),
                   retract_part_min_mm=round(last_part, 2), walk_drop_m=drop,
                   stages=[{k: v for k, v in r.items()} for r in rows])
        return out, rep

    def closed_posture(self, candidate):
        """Finger posture commanded while holding: the library close posture (the Pick command)."""
        return self.arm.fingers_q(candidate['close'])

    def targets(self, centre_com=False, y_override=None):
        """Part-origin targets (origin = CAD bounding-box centre) for align and for the end of the insert.
        The gripped (-x) end finishes SETBACK_M inside the mouth, as the source placement does
        (S13 origin x = 0.2318 = SETBACK_M - lo_x)."""
        # centre_com: the origin is offset so the COM (world y = -CAD z) sits on the slot centre line; the
        # part then stands on its base with no lateral offset (the settle study parts are laterally centred)
        y = float(y_override) if y_override is not None else self.y_c + (float(self.com[2]) if centre_com else 0.)
        o_align = np.array([self.mouth_x - FRONT_OFF_M - self.hi[0], y, self.z_c])
        o_final = np.array([self.mouth_x + SETBACK_M - self.lo[0], y, self.z_c])
        return o_align, o_final

    def _body_names(self):
        return sorted({self.m.body(self.m.geom_bodyid[g]).name for g in self.hand_geoms})

    def _body_dists(self, q, kind, geoms=None, pose=None):
        """Per hand body: minimum distance (m) to the rack (kind 'rack') or to the part pieces at pose (kind 'part')."""
        geoms = self.hand_geoms if geoms is None else geoms
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        by = {}
        for g in geoms:
            by.setdefault(self.m.body(self.m.geom_bodyid[g]).name, []).append(g)
        out = {}
        for name, gs in by.items():
            if kind == 'rack':
                out[name] = float(min(mj.mj_geomDistance(self.m, d, g, r, PART_QUERY_M, np.zeros(6))
                                      for g in gs for r in self.rack_geoms))
            else:
                out[name] = float(self._pieces_dist(d, gs, PART_QUERY_M, pose)[0])
        return out

    def _hand_rack(self, q):
        """Minimum distance (m, capped at PART_QUERY_M) from the hand geoms to the rack geoms at posture q."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        z = np.zeros(6)
        return min(mj.mj_geomDistance(self.m, d, g, r, PART_QUERY_M, z)
                   for g in self.hand_geoms for r in self.rack_geoms)

    def _part_dist(self, q, pose, geoms):
        """Minimum distance (m) from the part pieces (at world pose (p, R)) to geoms at posture q."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        return self._pieces_dist(d, geoms, PART_QUERY_M, pose)[0]
    def _palm_origin(self, q, o_stop):
        """Part origin during the push at posture q: o_stop until the leading hand geom (palm or finger)
        touches the part, then the smallest x that no hand geom penetrates (bisection)."""
        def pen(x):
            return self._part_dist(q, (np.array([x, o_stop[1], o_stop[2]]), ROT_X_90), self.hand_geoms)
        if pen(o_stop[0]) >= 0:
            return float(o_stop[0])
        lo, hi = float(o_stop[0]), float(o_stop[0]) + PUSH_MAX_M
        if pen(hi) < 0:
            raise Unreachable('palm would penetrate the part beyond %.2f m' % PUSH_MAX_M)
        for _ in range(30):
            mid = .5 * (lo + hi)
            if pen(mid) < 0:
                lo = mid
            else:
                hi = mid
        return hi

    def _hand_part(self, q, released):
        """Minimum hand-geom to part distance (m) at posture q, with the part at the released pose."""
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.m, d)
        return self._pieces_dist(d, self.hand_geoms, PART_QUERY_M, released)[0]
    def _stage_row(self, name, qs, ff, profile, released=None):
        """released: None while the part is in the hand, else a list of (p, R) part poses, one per posture."""
        cr, cl, ch, hp = [], [], [], []
        cf = getattr(self, 'clear_fingers', None)
        for i, q in enumerate(qs):
            rel = None if released is None else released[i]
            if rel is None and self.in_hand_pose_clear:
                dr, dl = self._clearance_in_hand(q)
            else:
                dr, dl = self._clearance(q, rel)
            cr.append(dr)
            if dl is not None:
                cl.append(dl)
            # DEVELOPMENT (TRIM_PLACE_MEASURED_FINGERS): the hand-rack check uses the measured finger posture while the
            # fingers are closed on the part. The commanded closure (the plan's q) is unchanged, so the grip is unchanged.
            qh = q
            if cf is not None and name in CLOSED_FINGER_STAGES:
                qh = np.array(q, float); qh[-7:] = cf
            ch.append(self._hand_rack(qh))
            if rel is not None:
                hp.append(self._hand_part(q, rel))
        ratio = float(np.max(np.abs(ff) / self.arm.limit))
        return dict(stage=name, n=len(qs), margin_min_rad=round(min(self._margin(q) for q in qs), 4),
                    clear_rack_min_mm=round(1000 * min(cr), 2),
                    clear_robot_min_mm=round(1000 * min(cl), 2) if cl else None,
                    hand_rack_min_mm=round(1000 * min(ch), 2),
                    hand_part_min_mm=round(1000 * min(hp), 2) if hp else None,
                    torque_ratio_max=round(ratio, 3))


def plan_insert(root, dest_slot, q_hold, T_wrist_part, candidate, *, base, torso_end=None, **kw):
    """Segment list for one insertion. Keyword options are those of InsertPlanner."""
    return InsertPlanner(root, dest_slot, base, torso_end=torso_end, **kw).plan(q_hold, T_wrist_part, candidate)
