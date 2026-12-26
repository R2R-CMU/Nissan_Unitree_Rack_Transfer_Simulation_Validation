"""Evaluation of one live run B (TRIM_RUN_B=1). python -B -m trimstack.run_b_judge RUN_FOLDER OUT.json     exit 0 only if every criterion holds. Needs TRIM_ROOT (scene model).
Reads the finished record only (simulator truth is allowed here): audit.json (contacts, counted by the engine at every step from the carry to the stop),
trajectory.npz (true state, 25 rows per second), insert_log.json (record of the driver), run_b_truth.json (true part pose at the state changes), state.json (phases of the engine)."""
import contextlib, functools, hashlib, io, sys, json, os, re
import numpy as np, mujoco as mj
from scipy.spatial import ConvexHull
from .run_b_wrist import picture_checksum
from .run_b_flow import HAND_ERR_MM, HAND_OFFSET_MM, body_of, drift_numbers, lag_of
from .arm_fk import PART_BODY
from .run_b_live import CHECK_SLOT_S, DOCK_SLOT_S, LAW_SLOT_S, PLAN_SLOT_S, REST_SLOT_S, REST_JOB, bend_text, differences, held_part, logged, registered, timetable
from .own_links_v2 import OwnLinks
from .slot_plan import ROW_S, RULE_MM, V_LIM
from scipy.spatial.transform import Rotation as Rot
FULL, FULL_TOL, STILL_S = 0.462, 0.005, 1.0                          # front depth of the plan at full depth (m), allowed shortfall, standstill
A_SAYS = ' (compares the SETTING a with its lowest allowed value; it says nothing about the errors of this run: for them see the lines of the pictures)'
LIM = dict(part_rack=3.0, hand_rack=5.0, own=5.0)                    # mm, as in S14_2b1_w25_v1 criterion 3
ROW_GAP_S = 0.0401         # largest step between two rows of the record from the take-over on (25 rows per second); a longer one could hide a posture
WRIST_PAIRS = (('right_wrist_roll_link', 'right_wrist_yaw_link'), ('right_elbow_link', 'right_wrist_pitch_link'))      # exempt by name from the 5 mm: two joints apart inside the wrist
# Own links on collision shape AND visible mesh (convex hull of each mesh). The planner looks at the collision shapes only: wrist to own shoulder 32.0 mm there, 18.9 mm on the surface. Pairs left out: see own_links_v2.py.
OWN_SURFACE_MM = dict(own_surface=5.0, own_surface_part=10.0, own_surface_wrist_pairs=1.0)      # all pairs; the held part to every link but the hand that holds it; the two wrist pairs
FOLLOW_MM, TURN_DEG, SHIFT_MM, CREEP_R2 = 3.0, 0.5, 3.0, (2.0, 2.0)     # criteria 4, 6 and 5 (mm/s, mm; criterion 5 takes the numbers that the log of the run names. Up to r2 they were fixed and the log does not name them)
OWN_ERROR = re.compile(r'(driver error|guard error|job error|path law|arm feedforward|arm target|rest rule (?:at the 0\.20 m stop|before stage 1))\b.*?:|\b[A-Z]\w*(Error|Exception)\b')      # an error of the program, not a refusal by a rule
# Criterion 10. Stage 1 is played with the part pose of the first wrist picture, or of the late one (TRIM_RUN_B_LATE_PICTURE); the program checks its rows with the part turned by 0 to 6.0 deg about the grip line. Every point of the part
# may be this far from the nearest pose between 0 and 6.0 deg. The program checks three of these poses (0, 2.7, 6.0 deg) at the measured stand; the steps of 0.5 deg were calculated before, for
# the stand of dry run A (smallest distance of all rows less the rule: header 9.39 mm, cheek and divider 12.96 mm, shelf 23.64 mm). When the row check of THIS run leaves less than 9.3 mm, its value is the limit.
RANGE = dict(turn_deg=6.0, grip_shift_mm=5.0, farthest_point_mm=9.3); CONTROL_TICK = 'the control program needs about 4 ms per 1 ms of simulated time; the simulated clock waits for it. It does not run in real time in this form (one core of a desktop computer, average of the offline replay, physics and sensor process not included)'
OUTSIDE = 'part outside the range that was checked'
CONTACTS = ('part_rack', 'part_floor', 'robot_rack', 'robot_part_other', 'left_arm')      # the five contact counts of the engine that criterion 2 needs, by name
SINCE_F2 = ('turn', 'leg_load', 'late_picture', 'before_stage1_s', 'left_arm_term', 'leg_forces', 'edge_window')      # places in the log of run B that are younger than that of the held part: a log with one of them names the held part, too
# Every place that the log of run r2 (24 Dec) has, the last one without the settings of the drift rule. A log with any other place is younger and names its settings; without them it is INVALID. `errors` and `end_kind` are in it already: alone they do not show a younger log
UP_TO_R2 = frozenset('end_kind errors estimates events fingers first_estimate flow_log inputs jobs label late nice numpy_huge_pages own_inputs played processors reason refused_in rest_at_stop rest_fits rest_record row_check slots stage1_start state takeover_late takeover_law waits wrist_pictures'.split())
LAW_JOB, ROOM_JOB = 'leg law of the take-over', 'part to hand in the late picture'      # the second one only with TRIM_RUN_B_GRIP_MOVED=refuse
STARTS = dict(stage1='stage1', leg1='entry', leg2='done')      # event of the driver, set in the same tick in which it starts to play this part: the two times are equal in r2, m1, f1 and f2
SLOT_LINES = dict(SOURCE_SLOT='slot', TARGET_SLOT='transfer')      # line of the registration: entry of config.json
ROUND_RAD = 2e-7      # the driver writes the rows with 7 digits: each of two rows can be off by half of the last one
SEGMENTS, JOBS = ('stage1', 'leg1', 'leg2'), ('dock wrist estimate', 'rest pose (all head pictures so far)', 'stage 1 row check', 'nominal plan', 'leg law table of stage 1', 'leg law table of the legs',
                                              'wrist estimate, picture 1', 'correction, leg 1', 'wrist estimate, picture 2', 'correction, leg 2')      # what the record of a run that ended with 'done' must hold
PATH = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint', 'waist_yaw_joint']


def slot_walls(m, d, slot):
    """Walls that enclose the ordered slot: name of the wall -> (axis, +1 or -1, position of its inner face in m). The part is inside when
    sign x (coordinate - position) is positive for every one of its points. Row and neighbours come from the scene description, the faces from the model."""
    with open(os.path.join(os.environ['TRIM_ROOT'], 'scene.json')) as f: racks = json.load(f)['racks']
    row = next(([s for s in r['slots'] if s['row'] == q['row']] for r in racks for q in r['slots'] if q['id'] == slot and r['id'] == 'destination'), None)
    if row is None: raise ValueError('target slot missing: %r in config.json is no slot of the destination rack' % (slot,))
    row.sort(key=lambda s: s['column']); n = [s['id'] for s in row].index(slot); r = row[0]['row']
    left = 'target_cheek%d_1' % (r - 1) if n == 0 else 'target_divider_%s' % row[n - 1]['id']; right = 'target_cheek%d_-1' % (r - 1) if n == len(row) - 1 else 'target_divider_%s' % slot
    face = lambda name, axis, sign: (axis, sign, float(d.geom_xpos[m.geom(name).id][axis] + sign * m.geom_size[m.geom(name).id][axis])); shelf = 'target_row%d_shelf' % r
    return {left: face(left, 1, -1), right: face(right, 1, 1), shelf: face(shelf, 2, 1), ('target_header' if r == 1 else 'target_row%d_shelf' % (r - 1)): face('target_header' if r == 1 else 'target_row%d_shelf' % (r - 1), 2, -1),
            'target_back': face('target_back', 0, -1), shelf + ' (front edge)': (0, 1, face(shelf, 0, -1)[2])}


def place(V, walls):
    """Name of the wall -> smallest distance of the points V to it in mm, negative when a point is on the other side."""
    return {k: 1e3 * float((sign * (V[:, axis] - at)).min()) for k, (axis, sign, at) in walls.items()}


@functools.lru_cache(maxsize=1)
def model(path):
    """Robot, racks and parts. Loaded once per process (2 GB); the evaluation only reads it."""
    return mj.MjModel.from_xml_path(path)


@functools.lru_cache(maxsize=1)
def own_links(path, part):
    """The reviewed tool (distances above 60 mm are not told apart), and the geoms of the two wrist pairs that it leaves out."""
    m = model(path); of = lambda n: [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == n and (m.geom_contype[g] or m.geom_conaffinity[g] or m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH)]
    return OwnLinks(m, part=part, reach=.06), [(p, a, b) for p in WRIST_PAIRS for a in of(p[0]) for b in of(p[1])]


def nearest_own(links, d):
    """For each rule of OWN_SURFACE_MM the smallest distance in mm, the two links, 'shape' or 'surface'. A posture that the tool cannot judge (part 50 mm or more away from the hand,
    positions not finite) counts as 0 mm, with its reason."""
    tool, wrist = links; w = min((1e3 * mj.mj_geomDistance(tool.m, d, a, b, .06, None), *p, 'shape or surface') for p, a, b in wrist)
    try:
        return dict(own_surface=tool.nearest(d), own_surface_part=tool.nearest(d, only='part'), own_surface_wrist_pairs=w)
    except ValueError as e:
        x = (0., 'NOT JUDGED: %s' % e, '', ''); return dict(own_surface=x, own_surface_part=x, own_surface_wrist_pairs=w)


def by_side(D):
    """Largest shift of the points towards shelf, divider and opposite wall (run_b_flow.SIDES), in the unit of D; world axes: y from the divider to the wall, z up."""
    return [float((-D[:, 2]).max()), float((-D[:, 1]).max()), float(D[:, 1].max())]


def carried(m, d, hull, qs, grips):
    """How far the stand alone (pelvis, waist roll, waist pitch) has carried the part since the first row: where it is, against where it would be at the same moment with the stand of the first row. Waist yaw and arm
    follow their command and count for neither. qs: joint positions of the rows; grips: part pose in the hand. Returns the largest shift by side and of any point [mm], None without rows."""
    if not qs: return None
    wid = m.body('right_wrist_yaw_link').id; free = int(m.joint(int(m.body('pelvis').jntadr[0])).qposadr[0]); own = [*range(free, free + 7), *(int(m.joint(n).qposadr[0]) for n in ('waist_roll_joint', 'waist_pitch_joint'))]; side, far = [], 0.
    def points(q, A): d.qpos[:] = q; mj.mj_kinematics(m, d); return (hull @ A[:3, :3].T + A[:3, 3]) @ d.xmat[wid].reshape(3, 3).T + d.xpos[wid]
    for q, A in zip(qs, grips):
        q0 = q.copy(); q0[own] = qs[0][own]; D = 1e3 * (points(q, A) - points(q0, A)); side.append(by_side(D)); far = max(far, float(np.linalg.norm(D, axis=1).max()))
    return [round(float(v), 2) for v in np.max(side, axis=0)] + [round(far, 2)]


# The turn that the runs up to f1 were checked with; their logs do not name it. Simulator truth of walk 25. Later runs name theirs
TURN_UP_TO_F1 = dict(axis=[-0.259, 0.598, 0.758], point_m=[0.150, 0.056, 0.008], deg=[2.7, 6.0], shift_m=0.)


def checked_range(first, T0, poses, hull, turn):
    """first: part pose of the first picture (or of the late one) as estimated, the one that stage 1 was checked with; T0: the true one at that picture; poses: true ones since then (all in the wrist frame).
    Largest turn since the picture, largest shift of the point of the grip line, and largest distance of a point of the part from the nearest pose that is turned by 0 deg to the allowance (121 steps)."""
    from .run_b_assembly import turned
    g, most = np.array(turn['point_m'], float), max(turn['deg'])
    at = lambda A, v: v @ A[:3, :3].T + A[:3, 3]; have = np.array([at(turned(first, a, turn), hull) for a in np.linspace(0., most, 121)]); out = []
    for A in poses:
        M = A @ np.linalg.inv(T0); out.append((np.degrees(Rot.from_matrix(M[:3, :3]).magnitude()), 1e3 * np.linalg.norm(at(M, g) - g), 1e3 * np.linalg.norm(have - at(A, hull), axis=2).max(1).min()))
    return dict(zip(RANGE, np.max(out, axis=0).tolist())), most


def by_axis(quats):
    """Turn of the pelvis since the first attitude [deg]: roll and pitch about its forward and its left axis at the first attitude, both made horizontal, and turn about the vertical. Pitch above 0: leaning forward; roll above 0: the head goes to the right. The squares add up to that of the whole turn."""
    r = Rot.from_quat(quats); x = r[0].as_matrix()[:, 0]; h = np.arctan2(x[1], x[0]); return np.degrees((r * r[0].inv()).as_rotvec()) @ np.array([[np.cos(h), -np.sin(h), 0.], [np.sin(h), np.cos(h), 0.], [0., 0., 1.]])


# insert_inputs.npz, 1 kHz: the row with the label s holds the attitude that the body had at s - 1 ms. Then it equals the film at every common row: 3e-13 deg at most in r2, m1, f1 and f2 (check of 24 Dec with the function below),
# 0.00000 deg in the walks 71 to 76 (review_cure_plan_aa325/takeover_exact_001.log)
RECORD_LAG_S, RECORD_STEP_S, SAME_ATTITUDE_DEG = .001, .0015, .001      # largest step inside the record; above this difference to the film the record is not that of this run, or not on its clock
# The end of the run is sim_seconds of audit.json, after the last step. The last state of the 1 kHz record lies 3.0 ms before it: r2 (refused), m1, f1, f2. A record that lacks one more row is 4 ms before it. 
RUN_END_S = .0035
RUN_END_LEAST_S = .0015      # no way out of the program ends the run earlier after the last state: 3.0 ms where run B ends itself, 2.0 ms at the general exit of the carry (reader aeef, 25 Dec). Less is an end of the run that is not that of this record
# The engine counts the contacts once per step of 1 ms (carry.ticks), from the tick on in which the phase becomes "Carry...". In that same tick it sets the flag `carrying`, logs the event with the time before the step (state.json), makes the step and then counts (engine.py: carrying=, event(phase), step(m,d), carry_eval.tick).
# So the count is the time from this event to sim_seconds: equal to 0.0 ms in r1, r2, m1, f1 and f2. No way is known that leads to a difference of one step (an error in between ends the run without audit.json), so one step more or less is refused; half a step is for the rounding of the two times in the files
COUNT_S, COUNT_TOL_S = .001, .0005
RECORD_END_S = .0025      # the tick that ends the run is not recorded any more (insert_cont writes the file inside it), the film has its row if it is one of the film ticks: the last state is then 2 ms before the last film row. 3 ms are a record that ends early


def end_of_the_run(audit, T):
    """(sim_seconds of audit.json, '') when it is a number and the film ends at most one film step before it, otherwise (None, the reason)."""
    end = audit.get('sim_seconds')
    if not number(end) or np.shape(end): return None, 'NOT RECORDED: sim_seconds'
    return (float(end), '') if -1e-6 <= end - T[-1] <= ROW_GAP_S else (None, 'end of the run at %.3f s (sim_seconds), last film row at %.3f s: the film does not reach the end of this run' % (end, T[-1]))


def every_step(ticks, began, end):
    """'' when the contacts were counted at every step from the event at `began` to the end of the run [s], otherwise what does not fit. It says how many steps were looked at, not which contacts were asked in a step."""
    return '' if abs(ticks * COUNT_S - (end - began)) <= COUNT_TOL_S else 'contacts counted at %d steps, the time from the start of the carry at %.3f s to the end of the run at %.3f s has %d' % (ticks, began, end, round((end - began) / COUNT_S))


def begins_in_time(began, rest):
    """'' when the carry, and with it the count of the contacts, started not later than the take-over by run B (event "rest") [s]. A later start with a count that fits it would leave out contacts of run B."""
    return '' if began <= rest + COUNT_TOL_S else 'the carry starts at %.3f s, later than the take-over at %.3f s: the contacts in between were not counted' % (began, rest)


def start_of_the_carry(run):
    """Time of the first event of the engine whose phase begins with "Carry" (state.json), or None."""
    try:
        with open(os.path.join(run, 'state.json')) as f: at = next(e['t'] for e in json.load(f)['events'] if str(e['phase']).startswith('Carry'))
    except (OSError, ValueError, KeyError, TypeError, StopIteration): return None
    return float(at) if number(at) and not np.shape(at) else None


def attitude_since(run, tick, began, T, film, end):
    """(times of the states [s], attitudes x, y, z, w, how far such a film row lies behind the record [ms] or None) from the tick of the take-over on, out of the 1 kHz record of the policy process; a film row behind its last state (at most one, see RECORD_END_S) is put to the end with the attitude of the film, so that no known turn is left out. Raises ValueError with the reason when this record cannot carry the judgement: then criterion 6 gets NO WORD.
    began: time of the event "rest" in the same log, set in the same call of the program as the tick. T, film: times and attitudes (x, y, z, w) of all rows of trajectory.npz; the record has to reach the last one and to agree with the film at every
    row since the take-over that both have.
    end: end of the run [s], see end_of_the_run; the last state lies 3 ms before it. A turn in rows that are missing there would not be seen: the film has one row per 40 ms only."""
    if tick is None or not np.isfinite(tick): raise ValueError('the log names no tick of the take-over')
    if not abs(tick - began) < RECORD_LAG_S / 2: raise ValueError('the log names two moments of the take-over: tick at %.3f s, event at %.3f s' % (tick, began))
    try:
        with np.load(os.path.join(run, 'insert_inputs.npz')) as z: s, A = np.array(z['t'], float).reshape(-1) - RECORD_LAG_S, np.array(z['attitude'], float)
    except Exception as e: raise ValueError('1 kHz record of the attitude not readable: %s' % type(e).__name__) from e
    if A.shape != (len(s), 4) or not np.isfinite(s).all() or not np.isfinite(A).all() or not (np.abs(np.linalg.norm(A, axis=1) - 1.) < 1e-3).all(): raise ValueError('1 kHz record of the attitude: wrong size or values that are no attitudes')
    k = s >= tick - RECORD_LAG_S / 2; s, A = s[k], A[k][:, [1, 2, 3, 0]]
    if not len(s) or s[0] - tick > RECORD_LAG_S / 2 or s[-1] < T[-1] - RECORD_END_S or len(s) < 2 or not (0. < np.diff(s)).all() or np.diff(s).max() > RECORD_STEP_S: raise ValueError('1 kHz record of the attitude does not cover the time from the take-over at %.3f s to the last film row at %.3f s without a gap' % (tick, T[-1]))
    if end is None or not RUN_END_LEAST_S <= end - s[-1] <= RUN_END_S: raise ValueError('end of the run not known' if end is None else '1 kHz record of the attitude ends %.1f ms before the end of the run at %.3f s, 3.0 ms are expected' % (1e3 * (end - s[-1]), end))
    rows = np.flatnonzero(T >= tick - 1e-6); at = np.clip(np.searchsorted(s, T[rows]), 1, len(s) - 1); at -= np.abs(s[at - 1] - T[rows]) < np.abs(s[at] - T[rows])
    both = np.abs(s[at] - T[rows]) < RECORD_LAG_S / 2; late = rows[~both]
    if not both.any() or (T[late] < s[-1]).any(): raise ValueError('film rows since the take-over without an attitude at their time in the 1 kHz record')
    away = float(np.degrees((Rot.from_quat(A[at[both]]).inv() * Rot.from_quat(film[rows[both]])).magnitude()).max())
    if not away <= SAME_ATTITUDE_DEG: raise ValueError('1 kHz record of the attitude and film differ by %.4f deg at a common time: not the same run or not the same clock' % away)
    return np.r_[s, T[late]], np.vstack([A, film[late]]), round(1e3 * float(T[late[-1]] - s[-1]), 1) if len(late) else None


def slip_in_the_hand(T, held, hull, picture_s, carry):
    """Movement of the part in the hand up to the last row of the record, from the true record. Reported only, no limit. Three starts: the first step of the carry (from the evaluator in the engine, origin of the part), the picture at the
    feet gate (nearest row) and one second before the end (both: the outer point of the part that moved most between the two rows, in the frame of the wrist)."""
    def moved(i):
        a, b = held(i), held(len(T) - 1); at = lambda A: hull @ A[:3, :3].T + A[:3, 3]
        return 1e3 * float(np.linalg.norm(at(b) - at(a), axis=1).max()), float(np.degrees(Rot.from_matrix(b[:3, :3] @ a[:3, :3].T).magnitude()))
    row = lambda s: int(np.abs(T - s).argmin()); out = dict(end_s=float(T[-1]), first_carry_step=None, picture=None, last_second=None)
    if carry.get('drift_end_mm') is not None and carry.get('drift_end_deg') is not None: out['first_carry_step'] = dict(origin_mm=carry['drift_end_mm'], turn_deg=carry['drift_end_deg'])
    if picture_s is not None and np.isfinite(picture_s) and T[0] - ROW_GAP_S <= picture_s <= T[-1]:
        i = row(picture_s); mm, deg = moved(i); out['picture'] = dict(picture_s=float(picture_s), row_s=float(T[i]), farthest_mm=round(mm, 2), turn_deg=round(deg, 3))
    i = row(T[-1] - 1.); s = float(T[-1] - T[i])
    if abs(s - 1.) <= ROW_GAP_S: mm, deg = moved(i); out['last_second'] = dict(seconds=round(s, 3), farthest_mm_per_s=round(mm / s, 2), turn_deg_per_s=round(deg / s, 3))
    return out


def the_held_part(source, slot):
    """Held part from the source slot of the order; the engine takes it from its own setting, and both must say the same."""
    if source != slot: raise ValueError('source slot: %s in order.json, %s in config.json' % (source, slot))
    return held_part(source)


def part_difference(m, a, n, b, rounding=0.):
    """'' when part a of model m and part b of model n are the same: mass, inertia, every collision and visible shape with its place in the frame of the part, its points and its contact settings, all bit by bit
    (inertia, its axes and the centre of mass within `rounding`). In one model the turn of the frame at the start counts too. Otherwise what differs first."""
    i, j = m.body(a).id, n.body(b).id; G, H = ([g for g in range(x.ngeom) if x.geom_bodyid[g] == k] for x, k in ((m, i), (n, j)))
    if len(G) != len(H) or not G: return '%d and %d shapes' % (len(G), len(H))
    for k in ('mass',) + (('quat',) if m is n else ()):
        if not np.array_equal(getattr(m, 'body_' + k)[i], getattr(n, 'body_' + k)[j]): return 'body ' + k
    for k in ('inertia', 'ipos', 'iquat'):
        if not np.abs(getattr(m, 'body_' + k)[i] - getattr(n, 'body_' + k)[j]).max() <= rounding: return 'body ' + k
    points = lambda x, g: x.mesh_vert[x.mesh_vertadr[k]:x.mesh_vertadr[k] + x.mesh_vertnum[k]] if (k := x.geom_dataid[g]) >= 0 else np.zeros((0, 3))
    for s, (g, h) in enumerate(zip(G, H)):
        for k in ('type', 'contype', 'conaffinity', 'condim', 'priority', 'pos', 'quat', 'size', 'friction', 'solref', 'solimp', 'solmix', 'margin', 'gap'):
            if not np.array_equal(getattr(m, 'geom_' + k)[g], getattr(n, 'geom_' + k)[h]): return 'shape %d: %s' % (s, k)
        if not np.array_equal(points(m, g), points(n, h)): return 'shape %d: points' % s
    return ''


def number(x):
    """x and everything in it are finite numbers; None, nan, a text or a yes/no are not."""
    try: return not isinstance(x, (bool, str)) and np.asarray(x).dtype.kind in 'fiu' and bool(np.isfinite(np.asarray(x, float)).all())
    except (TypeError, ValueError): return False


def passed(C):
    """Every criterion has a word and it is a pass. None (NO WORD) is no pass, neither is anything else that is no yes or no, and neither is a result without criteria."""
    return bool(C) and all(yes(v) for v in C.values())


def yes(v):
    """v is a yes: not 1, not a text, not a value that is no number."""
    return isinstance(v, (bool, np.bool_)) and bool(v)


def one(x):
    """x if it is a single finite number, otherwise None."""
    return x if number(x) and np.ndim(x) == 0 else None


def eight(q):
    """A row of joint values of the log as one number for each joint of the path. What is no number becomes nan, and a row of another length is nan everywhere: the rest of the record is judged all the same."""
    if not isinstance(q, list) or len(q) != len(PATH): return [np.nan] * len(PATH)
    return [float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else np.nan for v in q]


def usable(live):
    """Parts of the path and estimates of the log with a finite time (and as many rows of joints as of time, and pose); the names of those that have none. The others are taken out: nothing may be calculated with them. A single row that is not one number for each joint stays as a row without numbers (eight). The log itself stays as it is."""
    part = lambda x: number(x['t0']) and number(x['t']) and isinstance(x['q'], list) and len(x['q']) == len(x['t']); pose = lambda e: number(e['t_picture']) and number(e['W']) and np.shape(e['W']) == (4, 4)
    bad = [x['seg'] for x in live['played'] if x['t'] and not part(x)] + ['estimate of leg %s' % e['leg'] for e in live['estimates'] if not pose(e)]
    return dict(live, played=[dict(x, q=[eight(q) for q in x['q']]) if x['t'] else x for x in live['played'] if not x['t'] or part(x)], estimates=[e for e in live['estimates'] if pose(e)]), bad


def without_rows(first, live, unusable):
    """Parts of the path that the driver has started, by its event, and of which the log holds no rows: what the wrist had to do then is not known. An event without a usable time is a start, too. A leg that is refused in the tick of its own event has none, rightly. first: event -> its first time."""
    ended = lambda at: number(at) and number(first.get('refused')) and abs(first['refused'] - at) <= COUNT_S / 2
    return [n for n, e in STARTS.items() if e in first and n not in unusable and not any(x['seg'] == n and x['t'] for x in live['played']) and not ended(first[e])]


def slots_not_as_registered(text, have, live):
    """What is wrong with the two slots of config.json against the lines SOURCE_SLOT = S13 and TARGET_SLOT = D01 of the registration, each there once as a whole line; '' when both are the registered ones, None when they cannot be compared: a registration without both lines, and a log without leg_forces
    (runs up to f2, before this rule). The lines stand outside the settings block: that one is read by the driver, too, and names settings of the driver only."""
    lines = {n: re.findall(r'(?m)^%s\b(.*)$' % n, text) for n in SLOT_LINES}
    if not any(lines.values()) and 'leg_forces' not in live: return None
    says = []
    for n, k in SLOT_LINES.items():
        if len(lines[n]) != 1 or not re.fullmatch(r' = [SD]\d\d', lines[n][0]): says.append('%s: %s in the registration' % (n, 'NOT NAMED' if not lines[n] else 'no single line %s = SLOT' % n)); continue
        if have.get(k) != lines[n][0][3:]: says.append('%s: config.json %s, registration %s' % (n, have.get(k), lines[n][0][3:]))
    return '; '.join(says)


def rows_not_as_planned(live):
    """One text for each thing by which the rows of a played part are not the whole plan. The wrist is compared with these rows at the film times only: a broken row between two of them, or a missing one, would pass unseen. The end that was planned is known without the rows. A leg: time to its stop minus the slot
    of its correction. Stage 1: its first hand picture, taken picture_after_s after the arm stands. Both on the clock of 1 ms, the rows on a grid of 10 ms, so the plan ends 0 to 9 ms after the last row (r2, m1, f1, f2: 2 to 6 ms), and one row less or more is outside. When the first picture did not come,
    the driver notes it and asks once more: then the time of the first request counts. A run that was refused before the first picture has no reference for stage 1. Returns these texts, and those about a number of rows that could not be compared."""
    from .run_b_live import FRAME_WAIT_S
    says, not_compared, slot, wait = [], [], slots_of(live), one((live.get('waits') or {}).get('picture_after_s'))
    lost = [one(e[0]) - FRAME_WAIT_S - COUNT_S for e in live['events'] if one(e[0]) is not None and str(e[1]).startswith('no wrist picture within')]
    for x in live['played']:
        if not x['t']: continue
        n, t = x['seg'], np.asarray(x['t'], float); bad = [i for i, q in enumerate(x['q']) if not number(q)]
        if bad: says.append('%s: %d of %d rows without %d finite joint values, first at %.2f s' % (n, len(bad), len(t), len(PATH), t[bad[0]]))
        if abs(t[0]) > 1e-6 or (np.abs(np.diff(t) - ROW_S) > 1e-6).any(): says.append('%s: rows not every %.0f ms from 0 on' % (n, 1e3 * ROW_S)); continue
        if n == 'stage1':
            seen = [p for p in lost + [one(s.get('t_picture')) for s in live.get('wrist_pictures') or []] if p is not None and p > x['t0']]
            if not seen and live['state'] != 'done' and not any(y['seg'] != n and y['t'] for y in live['played']): not_compared.append('stage1: %d rows, number NOT COMPARED, the run ended before its first hand picture' % len(t)); continue
            end = min(seen) - wait - x['t0'] if seen and wait is not None else None
        else: stop, s = one(x.get('t_to_stop_s')), slot.get('correction, leg %s' % n[3:]); end = stop - s if stop is not None and s is not None else None
        if end is None: says.append('%s: planned end NOT RECORDED' % n)
        elif not -COUNT_S / 2 <= end - t[-1] < ROW_S - COUNT_S / 2: says.append('%s: %d rows, the last at %.3f s, planned end %.3f s' % (n, len(t), t[-1], end))
    return says, not_compared


def target_jumps(live):
    """One text for each played part whose joints move faster between two rows than the planner allows itself (slot_plan.py: V_LIM, rule 'joint speed' of path_rules, the same difference of rows). It is a guard against a jump. The loader of stage 1 has no such rule; its paths are designed for 0.60 rad/s, so the guard is milder there on purpose and no check of the design rule. At the film times alone such a value is not seen.
    Rows farther apart than 10 ms may move farther: that a row is missing is said by rows_not_as_planned. A value that is no finite number is no jump."""
    says = []
    for x in live['played']:
        if len(x['t']) < 2: continue
        q, t = np.array(x['q'], float), np.asarray(x['t'], float); step, most = np.abs(np.diff(q, axis=0)), V_LIM * np.maximum(np.diff(t), ROW_S)[:, None] + ROUND_RAD; far = np.argwhere(np.isfinite(step) & (step > most))
        if len(far): i, j = far[0]; says.append('%s: %s moves %.4f rad between the rows at %.2f and %.2f s, limit %.4f rad (%.2f rad/s); %d such steps' % (x['seg'], PATH[j], step[i, j], t[i], t[i + 1], most[i, 0], V_LIM, len(far)))
    return says


def slots_of(live):
    """Name of a calculation -> its slot [s] as the driver gives it: from the settings in the log of the run, which criterion 0 compares with the registration (up to f1 the log names only those of estimate and corrections), otherwise the one that is fixed in the program. None where the setting is missing or no number."""
    from .insert_cont import H_BUILD_S
    s, b, late = live.get('slots') or {}, live.get('before_stage1_s'), (live.get('late_picture') or {}).get('setting'); one = lambda x: x if number(x) and np.ndim(x) == 0 else None; named = lambda k: None if one(s.get(k)) is None else s[k] / 1e3; before = lambda fixed: fixed if b is None else one(b); est = named('W_ESTIMATE_TICKS')
    return {JOBS[0]: DOCK_SLOT_S, REST_JOB: REST_SLOT_S, 'nominal plan': before(PLAN_SLOT_S), 'leg law table of stage 1': before(LAW_SLOT_S), 'stage 1 row check': one(late.get('check_s')) if isinstance(late, dict) else before(CHECK_SLOT_S), 'leg law table of the legs': LAW_SLOT_S, **({ROOM_JOB: one(late.get('check_s'))} if isinstance(late, dict) else {}),
            **dict.fromkeys(('wrist estimate, late picture', 'wrist estimate, picture 1', 'wrist estimate, picture 2'), est), 'correction, leg 1': named('CORRECT_TICKS'), 'correction, leg 2': named('CORRECT_LEG2_TICKS'), LAW_JOB: H_BUILD_S}


def other_slots(live):
    """One text for each calculation of the log whose slot is missing, unknown or another one than slots_of says: a time that is inside a wrong slot is not shown to be in time."""
    want, law = slots_of(live), live.get('takeover_law'); ok = lambda x: number(x) and np.ndim(x) == 0 and x > 0; say = lambda x: '%.7g s' % x if ok(x) else 'NOT RECORDED' if x is None else 'NO SLOT (%s)' % str(x)[:20]
    have = [(j['name'], j.get('slot_s'), '') for j in live['jobs']] + ([(LAW_JOB, law[1], '')] if of_the_law(law) else [])      # the times of the take-over law are missing: that is NOT PASSED already
    have += [(str(x.get('name')), x.get('slot_s'), ' (times with the late picture)') for x in (live.get('late_picture') or {}).get('times') or []]      # the same calculations a second time, as the driver had them before stage 1
    return ['slot of %s%s: %s in the log, %s by setting or program' % (n, where, say(h), say(want[n]) if n in want else 'NOT KNOWN') for n, h, where in have if n not in want or not (ok(h) and ok(want[n]) and abs(h - want[n]) < 1e-9)]


def of_the_law(law):
    """The take-over law in the log: start, slot and computing time, three numbers."""
    return number(law) and np.shape(law) == (3,)


def misplaced(live, begin, end):
    """Name of a played part -> why its start in the log cannot be right: outside the film rows from the take-over to the end, not at the event of the driver that belongs to it, or not in the order stage 1, leg 1, leg 2 (then both neighbours).
    With a wrong start the wrist would be compared with another target, or with none, and the criterion would hold for time that nobody judged."""
    names = [x['seg'] for x in live['played'] if x['t']]; t0, first, why = {x['seg']: float(x['t0']) for x in live['played'] if x['t']}, {}, {n: '%s is in the log %d times' % (n, names.count(n)) for n in names if names.count(n) > 1}
    for e in live['events']: first.setdefault(e[1], e[0])
    for n, s in t0.items():
        if n in why: continue
        at = first.get(STARTS.get(n))
        if not begin - 1e-6 <= s <= end + 1e-6: why[n] = 'start of %s at %.3f s, the film shows %.3f to %.3f s' % (n, s, begin, end)
        elif not number(at) or not abs(at - s) <= COUNT_S / 2: why[n] = 'start of %s at %.3f s, event "%s" %s' % (n, s, STARTS.get(n), 'at %.3f s' % at if number(at) else 'NOT RECORDED')
    n = [s for s in SEGMENTS if s in t0 and s not in why]
    for a, b in zip(n, n[1:]):
        if not t0[a] < t0[b]: [why.setdefault(x, 'start of %s at %.3f s, start of %s at %.3f s: not in this order' % (a, t0[a], b, t0[b])) for x in (a, b)]
    return why


def judge(run, registration=None):
    """All results of one run; 'criteria' holds one True or False per criterion, or None: NO WORD, its record is missing or unusable ('no_word' says what; possible for 0, 1, 2, 4, 5, 6, 7, 8 and 10). None is no pass: the run has not passed then."""
    def load(n):
        with open(os.path.join(run, n)) as f: return json.load(f)
    audit, log = load('audit.json'), load('insert_log.json'); live = log.get('run_b')
    if live is None: raise ValueError('no run B record in insert_log.json: not a run with TRIM_RUN_B=1')
    if 'error' in live: raise ValueError('run B record in insert_log.json: %s' % live['error'])
    where = os.path.join(os.environ['TRIM_ROOT'], 'g1_free.xml'); m, held = model(where), the_held_part(load('order.json')['order'].get('source'), load('config.json').get('slot')); other = part_difference(m, held, m, PART_BODY); d = mj.MjData(m); z = np.load(os.path.join(run, 'trajectory.npz')); T, Q = z['time'], z['qpos']
    if not live.get('events'): raise ValueError('run B ended before its driver made a step: its log has no event. End of the run: %s' % (audit.get('stop') or live.get('reason') or 'NOT RECORDED'))      # every end before the take-over without the feet gate: a loss of the part in the posture phase or in the first stand, a leg of the walk that failed
    if 'turn' in live and not live['turn']: raise ValueError('the log of run B names no turn of the part in the hand (its place is empty)')      # logs up to f1 do not have this place
    if live.get('held_part') != held and ('held_part' in live or any(k in live for k in SINCE_F2)): raise ValueError('held part: %s in the log of run B, %s in the order' % (live.get('held_part', 'NOT NAMED'), held))      # logs up to f1 do not name it
    if not np.isfinite(T).all(): raise ValueError('trajectory.npz has times that are not finite')
    if not np.isfinite(Q).all(): raise ValueError('trajectory.npz has positions that are not finite')      # in any row and column: max and min of Python skip a value that is no number, so a criterion could hold by it
    if Q.shape[1] != m.nq: raise ValueError('trajectory has %d values, the model %d' % (Q.shape[1], m.nq))
    if other: raise ValueError('%s is not the part of the planner (%s): %s' % (held, PART_BODY, other))
    live, unusable = usable(live); links = own_links(where, held); B = lambda g: m.body(m.geom_bodyid[g]).name
    col = [g for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
    part = [g for g in col if B(g) == held]; rack = [g for g in col if B(g).startswith(('target_cart', 'source_cart')) or (B(g).startswith('part_') and B(g) != held)]      # both racks and all other parts
    hand = [g for g in col if B(g).startswith(('right_hand', 'right_wrist', 'right_elbow_link'))]
    body = [g for g in col if B(g) in ('torso_link', 'pelvis', 'right_shoulder_pitch_link', 'right_shoulder_roll_link', 'right_shoulder_yaw_link', 'right_elbow_link', 'right_wrist_roll_link', 'right_wrist_pitch_link', 'right_wrist_yaw_link')
            or B(g).startswith(('left_shoulder', 'left_elbow', 'left_wrist', 'left_hand'))]
    chain = ['torso_link', 'right_shoulder_pitch_link', 'right_shoulder_roll_link', 'right_shoulder_yaw_link', 'right_elbow_link', 'right_wrist_roll_link', 'right_wrist_pitch_link', 'right_wrist_yaw_link']
    def near(a, b):                                                       # neighbours, the fingers among themselves, and the two wrist pairs that are exempt by name
        for x, y in ((a, b), (b, a)):
            if x.startswith('right_hand'): return y.startswith('right_hand') or y == 'right_wrist_yaw_link'
        if a in chain and b in chain: return abs(chain.index(a) - chain.index(b)) <= (2 if min(chain.index(a), chain.index(b)) >= 4 else 1)
        return False
    own = [(a, b) for a in hand for b in body if a != b and not near(B(a), B(b))] + [(a, b) for a in part for b in body]
    pairs = dict(part_rack=[(a, b) for a in part for b in rack], hand_rack=[(a, b) for a in hand for b in rack], own=own)
    LIST = {k: np.array(v) for k, v in pairs.items()}; REACH = {k: (m.geom_rbound[v[:, 0]] + m.geom_rbound[v[:, 1]]) for k, v in LIST.items()}; assert all(len(v) for v in LIST.values()) and not any((np.asarray(m.geom_type)[np.unique(v)] == int(mj.mjtGeom.mjGEOM_PLANE)).any() for v in LIST.values())
    soles = {n: m.body(n + '_ankle_roll_link').id for n in ('left', 'right')}; feet = {n: [] for n in soles}
    pid, wid, base = m.body(held).id, m.body('right_wrist_yaw_link').id, m.body('pelvis').id; free = int(m.jnt_qposadr[m.body_jntadr[base]])
    vis = [g for g in range(m.ngeom) if m.geom_bodyid[g] == pid and m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH]; pts = []
    for g in vis:
        k = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
        pts.append(v @ Rot.from_quat(m.geom_quat[g][[1, 2, 3, 0]]).as_matrix().T + m.geom_pos[g])
    pts = np.vstack(pts); hull = pts[ConvexHull(pts).vertices]; mj.mj_kinematics(m, d); slot = load('config.json').get('transfer'); walls = slot_walls(m, d, slot); adr = [m.joint(n).qposadr[0] for n in PATH]
    first = {}
    for e in live['events']: first.setdefault(e[1], e[0])
    t0 = first.get('rest', live['events'][0][0]); run_end, no_end = end_of_the_run(audit, T); no_rows = without_rows(first, live, unusable); wrong_start = misplaced(live, t0, float(T[-1])); unusable += [n for n in SEGMENTS if n in wrong_start]; live = dict(live, played=[x for x in live['played'] if not x['t'] or x['seg'] not in wrong_start]); rows = np.where(T >= t0 - 1e-6)[0]; R = dict(t=[], part_rack=[], hand_rack=[], own=[], front=[], inside=[], W=[], H=[], pel=[], follow=[], pair=[], surface=[], lag=[])
    longest = float(np.diff(np.r_[t0, T[rows], *([float(audit['sim_seconds'])] if number(audit.get('sim_seconds')) else [])]).max()) if len(rows) else float('inf')      # the time from the last film row to the end of the run counts, too
    def target(t):
        p = [x for x in live['played'] if x['t'] and t >= x['t0']]
        if not p: return None
        p = p[-1]; return np.array([np.interp(t - p['t0'], p['t'], c) for c in np.array(p['q']).T])
    for i in rows:
        q = Q[i]; d.qpos[:] = q; mj.mj_kinematics(m, d); X, p = d.xmat[pid].reshape(3, 3).copy(), d.xpos[pid].copy(); H, h = d.xmat[wid].reshape(3, 3).copy(), d.xpos[wid].copy()
        for n, b in soles.items(): feet[n].append((d.xmat[b].reshape(3, 3).copy(), d.xpos[b].copy()))
        worst = []
        for k, lst in pairs.items():
            L = LIST[k]; e = d.geom_xpos[L[:, 0]] - d.geom_xpos[L[:, 1]]; gap = np.sqrt(np.einsum('ij,ij->i', e, e)) - REACH[k]; v = (80., '', '')      # bounding spheres first
            close = np.flatnonzero(gap < .08)
            for n in close[np.argsort(gap[close])]:
                if 1e3 * gap[n] >= v[0]: break
                x = 1e3 * mj.mj_geomDistance(m, d, int(L[n, 0]), int(L[n, 1]), 0.08, None)
                if x < v[0]: v = (x, B(L[n, 0]), B(L[n, 1]))
            R[k].append(v[0]); worst.append(v)
        R['surface'].append(nearest_own(links, d))
        V = hull @ X.T + p; R['t'].append(T[i]); R['front'].append(V[:, 0].max()); R['inside'].append(place(V, walls)); R['pair'].append(worst); R['pel'].append(np.r_[d.xpos[base], Rot.from_matrix(d.xmat[base].reshape(3, 3)).as_quat()])
        A = np.eye(4); A[:3, :3] = H.T @ X; A[:3, 3] = H.T @ (p - h); R['W'].append(A); R['H'].append(H.copy())
        qt = target(T[i])
        if qt is None: R['follow'].append(0.); R['lag'].append([0.] * 3)
        else:
            d.qpos[adr] = qt; mj.mj_kinematics(m, d); R['follow'].append(1e3 * np.linalg.norm(d.xpos[wid] - h)); R['lag'].append(by_side(1e3 * (V - (hull @ A[:3, :3].T + A[:3, 3]) @ d.xmat[wid].reshape(3, 3).T - d.xpos[wid])))
    t = np.array(R['t']); res, C = dict(held_part=held, no_word={}), {}
    def no_word(name, why): C[name], res['no_word'][name] = None, why
    def low(k):
        v = np.array(R[k]); i = int(v.argmin()); w = R['pair'][i][list(pairs).index(k)]; return dict(least_mm=round(float(v[i]), 2), t=round(float(t[i]), 2), pair=[w[1], w[2]], limit_mm=LIM[k])
    f = audit['carry'].get('faults') or {}
    stop = str(audit['stop']); res['error_of_the_program'] = (OWN_ERROR.search(stop) or [''])[0]
    C['1 named end that fits the state, no error of the program'] = stop.startswith({'done': ('run B: end of leg 2 reached',), 'refused': ('FAILED: run B refused by name: ', 'run B stopped by name in the slot')}.get(live['state'], ('no such state',))) and not res['error_of_the_program']
    seen = {x['seg'] for x in live['played'] if x['t']} | {'estimate of leg %s' % e['leg'] for e in live['estimates']} | {j['name'] for j in live['jobs']}      # a check without its data must not pass
    rack = live.get('rack_check') or {}; res['rack_refuses'] = str(rack.get('setting')).startswith('refuse'); newest = {e['leg']: e['t_picture'] for e in live['estimates']}
    seen |= {'rack check of leg %s' % x['leg'] for x in rack.get('records') or [] if x.get('rule') == 0 and x.get('t_picture') == newest.get(x['leg'])}      # only the accepted check of the picture that this leg was corrected with
    res['missing_in_the_record'] = [n for n in SEGMENTS + ('estimate of leg 1', 'estimate of leg 2') + JOBS + (('wrist estimate, late picture',) if isinstance((live.get('late_picture') or {}).get('setting'), dict) else ()) + ((ROOM_JOB,) if (live.get('grip_moved') or {}).get('setting') == 'refuse' else ()) + (('rack check of leg 1', 'rack check of leg 2') if res['rack_refuses'] else ()) if n not in seen and n not in unusable] if live['state'] == 'done' else []
    res['end_kind'], res['processors'] = live.get('end_kind', 'NOT RECORDED'), live.get('processors')      # what the driver says about its refusal: rule, error or alarm, also when the text does not name a type
    res['errors'] = live['errors'] if isinstance(live.get('errors'), list) else 'NOT RECORDED'      # a list, also an empty one; failed fits and missing pictures, also when a second picture was good
    C['1 named end that fits the state, no error of the program'] &= not res['missing_in_the_record'] and res['errors'] in ([], 'NOT RECORDED') and res['end_kind'] == dict(refused='rule').get(live['state'])
    why = '; '.join((['NOT RECORDED: errors'] if res['errors'] == 'NOT RECORDED' else []) + (['in the log, but without a usable time or pose: ' + ', '.join(unusable)] if unusable else []) + list(wrong_start.values()) + ['event of %s in the log, but no rows of it' % n for n in no_rows])
    if why and C['1 named end that fits the state, no error of the program']: no_word('1 named end that fits the state, no error of the program', why)
    res['solver_warnings'], res['contact_steps'], res['other_parts_moved_mm'] = audit.get('solver_warnings'), audit['carry'].get('ticks'), audit.get('neighbor_drift_mm')      # warnings: contacts can be missing then
    lost, fall = (audit['carry'].get(k) for k in ('lost_part', 'fall')); two = '2 no contact with the racks or the floor, no foreign robot contact with the part, no left-arm contact, part not lost, no fall (every step)'
    C[two] = not (any(number(v) and v != 0 for v in f.values()) or lost is True or fall is True or (number(res['solver_warnings']) and res['solver_warnings'] != 0))
    gone = [k for k in list(CONTACTS) + [k for k in f if k not in CONTACTS] if not number(f.get(k))] + [k for k, v in (('lost_part', lost), ('fall', fall)) if not isinstance(v, bool)] + [k for k in ('solver_warnings', 'contact_steps') if not number(res[k])]
    carried_from = start_of_the_carry(run); res['carry_from_s'] = carried_from
    gone += ['sim_seconds'] if no_end.startswith('NOT RECORDED') else []; gone += ['start of the carry (state.json)'] if carried_from is None else []
    few = '' if gone else no_end or begins_in_time(carried_from, t0) or every_step(res['contact_steps'], carried_from, run_end)
    if (gone or few) and C[two]: no_word(two, 'NOT RECORDED: ' + ', '.join(gone) if gone else few)      # what the record does hold and is broken stays NOT PASSED
    for k in LIM: res[k] = low(k)
    res['smallest_in_the_last_row'] = {}             # reported only: then the gap was still getting smaller when the record ended (argmin takes the first of equal values, so not when nothing is near: all rows 60 or 80 mm)
    for k in (*LIM, *OWN_SURFACE_MM):
        v = np.array(R[k] if k in LIM else [x[k][0] for x in R['surface']]); i = int(np.abs(t - (t[-1] - 1.)).argmin())
        if len(v) > 1 and int(v.argmin()) == len(v) - 1: res['smallest_in_the_last_row'][k] = dict(now_mm=round(float(v[-1]), 2), before_mm=round(float(v[i]), 2), before_s=round(float(t[-1] - t[i]), 2))
    start = {x['seg']: x['t0'] for x in live['played'] if x['t']}; part_of = [max((s for s in start if start[s] <= x), key=start.get, default='before stage 1') for x in t]      # leg 1 lasts until leg 2 starts, with its standstill
    for rule, limit in OWN_SURFACE_MM.items():
        res[rule] = {s: (lambda i: dict(least_mm=round(float(R['surface'][i][rule][0]), 2), t=round(float(t[i]), 2), pair=list(R['surface'][i][rule][1:3]), kind=R['surface'][i][rule][3], limit_mm=limit))(
            min((i for i, x in enumerate(part_of) if x == s), key=lambda i: R['surface'][i][rule][0])) for s in dict.fromkeys(part_of)}
    res['largest_step_of_the_record_s'] = round(longest, 4); C['3 real distances (racks, other parts, own links)'] = longest <= ROW_GAP_S and all(res[k]['least_mm'] >= LIM[k] for k in LIM) and all(x['least_mm'] >= limit for rule, limit in OWN_SURFACE_MM.items() for x in res[rule].values())
    four, lost_seg = '4 wrist within %.0f mm of the played target' % FOLLOW_MM, [n for n in unusable if n in SEGMENTS] + [n for n in wrong_start if n not in SEGMENTS] + no_rows
    held_to = [any(x['t'] and x['t0'] <= u <= (x['t0'] + x['t'][-1] if lost_seg else np.inf) for x in live['played']) for u in t]      # film rows with a played target; when a part of the path was taken out, only rows inside a part that is left: what was played at the other times is not known
    res['follow_mm'] = round(float(np.max(np.array(R['follow'])[held_to])), 2) if any(held_to) else None; C[four] = res['follow_mm'] is None or res['follow_mm'] <= FOLLOW_MM
    (not_planned, not_compared), res['target_jumps'] = rows_not_as_planned(live), target_jumps(live); res['rows_not_as_planned'] = not_planned + not_compared; C[four] = C[four] and not res['target_jumps']
    if C[four] and (lost_seg or res['follow_mm'] is None or not_planned): no_word(four, 'judged without a part of the record that has no usable time or pose, or no rows: ' + ', '.join(lost_seg) if lost_seg else 'no film row with a played target' if res['follow_mm'] is None else 'the played rows are not the whole plan: ' + '; '.join(not_planned))
    try: run_rule = drift_numbers(live['drift_rule']) if 'drift_rule' in live else {}
    except ValueError: run_rule = {}                 # not usable: INVALID by the comparison of the settings
    CREEP = (run_rule['b_mm_s'], run_rule['a_mm']) if run_rule else CREEP_R2
    if registration is not None or not UP_TO_R2.issuperset(live):      # the settings with which the run was started must be in its log and must be the registered ones: otherwise the run is INVALID. Only runs up to r2 have neither
        why, slots_say = 'no registration given to the evaluation', None
        if registration is not None:
            try:
                with open(registration, 'rb') as f: data = f.read()
                res['registration_sha256'] = hashlib.sha256(data).hexdigest(); named, ran = registered(data.decode()), logged(live, log.get('balance'))
                why = differences(named, ran); slots_say = slots_not_as_registered(data.decode(), load('config.json'), live)
                if 'left_arm_term' in live and any(x['t'] for x in live['played']) and not isinstance((live.get('leg_law') or {}).get('left_arm_term'), bool): why = '; '.join(x for x in (why, 'left_arm_term: a part of the path was played, but the law that ran does not say whether it had the term') if x)
                if 'leg_forces' in live and any(x['t'] for x in live['played']) and (live.get('leg_law') or {}).get('forces') is None: why = '; '.join(x for x in (why, 'leg_forces: a part of the path was played, but the law that ran does not say which forces it had') if x)
            except (OSError, ValueError, KeyError, TypeError) as e: why = '%s: %s' % (type(e).__name__, e)
        res['invalid'] = why; C['0 valid: settings of the run as registered'] = not why; res['slots_against_the_registration'] = 'NOT COMPARED' if slots_say is None else slots_say or 'as registered'
        if not why and slots_say: no_word('0 valid: settings of the run as registered', 'slots of the run: ' + slots_say)
    W = np.array(R['W']); cr = []                    # drift of the part in the hand since each picture, largest over all outer vertices
    for e in live['estimates']:
        k = int(np.abs(t - e['t_picture']).argmin()); nxt = [x['t_picture'] for x in log['run_b']['estimates'] if number(x.get('t_picture')) and x['t_picture'] > e['t_picture']]; end = nxt[0] if nxt else t[-1]
        P0 = hull @ W[k][:3, :3].T + W[k][:3, 3]; est = np.array(e['W']); err = 1e3 * np.linalg.norm(hull @ est[:3, :3].T + est[:3, 3] - P0, axis=1).max()
        E0 = hull @ est[:3, :3].T + est[:3, 3]; ex, where, rule, plan, most = 0., None, 0., 0., (-1., 0., 0.)      # reported only: most = the largest drift over all film rows since the picture, up to the next picture or the end of the record; rule = sideways or down alone, from the TRUE pose at the picture; plan = the same from the ESTIMATED pose, which is what the planner allows for
        for i in [i for i in range(k, len(t)) if t[i] <= end]:
            D = 1e3 * (hull @ W[i][:3, :3].T + W[i][:3, 3] - P0); room = D @ R['H'][i].T; v = int(np.linalg.norm(D, axis=1).argmax()); budget = CREEP[0] * (t[i] - t[k]) + CREEP[1]
            far = float(np.linalg.norm(D[v])); over = far - budget; most = max(most, (far, float(t[i] - t[k]), budget)); side_down = max(np.abs(room[:, 1]).max(), (-room[:, 2]).max()) - budget
            if where is None or over > ex:
                ex, where = over, dict(after_s=round(float(t[i] - t[k]), 2), total_mm=round(float(np.linalg.norm(D[v])), 2), sideways_mm=round(float(room[v, 1]), 2), down_mm=round(float(-room[v, 2]), 2), into_the_rack_mm=round(float(room[v, 0]), 2))
            rule = side_down if i == k else max(rule, side_down)
            A = 1e3 * (hull @ W[i][:3, :3].T + W[i][:3, 3] - E0) @ R['H'][i].T; a = max(np.abs(A[:, 1]).max(), (-A[:, 2]).max()) - budget; plan = a if i == k else max(plan, a)
        cr.append(dict(leg=e['leg'], t_picture=e['t_picture'], error_of_the_estimate_mm=round(float(err), 2), drift_above_budget_mm=round(float(ex), 2), worst_point_then=where, largest_drift=dict(mm=round(most[0], 2), after_s=round(most[1], 2), allowed_then_mm=round(float(most[2]), 2)), sideways_or_down_above_budget_mm=round(float(rule), 2), planner_allowance_exceeded_mm=round(float(plan), 2)))
    five = '5 drift of the part in the hand within %.1f mm/s x time + %g mm' % CREEP; res['pictures'] = cr; C[five] = bool(cr) and all(x['drift_above_budget_mm'] <= 0 for x in cr)
    beside = ['estimate of leg %s' % x['leg'] for x in cr if not np.abs(t - x['t_picture']).min() <= ROW_GAP_S or x['worst_point_then'] is None]      # no film row at that time: nothing was measured from this picture
    lost_est = [n for n in unusable if n not in SEGMENTS]; timeless = beside or not all(number(e.get('t_picture')) for e in log['run_b']['estimates'])      # each picture ends the time of the one before it: without its time the others were judged over a wrong time, too
    if (lost_est or beside) and (C[five] or timeless or not cr): no_word(five, '; '.join((['judged without a part of the record that has no usable time or pose: ' + ', '.join(lost_est)] if lost_est else []) + (['no film row at the time of the picture: ' + ', '.join(beside)] if beside else [])))
    start_of = {x['seg']: (x['t0'], x['t0'] + x['t'][-1]) for x in live['played'] if x['t']}; seen_at = {n: [e['t_picture'] for e in live['estimates'] if e['leg'] == n] for n in (1, 2)}      # REPORTED ONLY, no criterion: what the settings allow for, against what happened
    def between(a, b, rows=rows): n = [i for i in range(len(t)) if a - 1e-6 <= t[i] <= b + 1e-6]; return carried(m, d, hull, [Q[rows[i]] for i in n], [R['W'][i] for i in n])
    named = run_rule; res['body_motion_mm'] = {}
    for n in (1, 2):                                 # leg 1: from its last picture to the first one at the stop; leg 2: from its last picture to the end of the standstill. A leg that was not played has no motion
        end = None if 'leg%d' % n not in start_of or not seen_at[n] else min(seen_at[2], default=t[-1]) if n == 1 else start_of['leg2'][1] + STILL_S
        res['body_motion_mm']['leg %d' % n] = dict(set=None if 'body_mm' not in named else list(named['body_mm'][n - 1]), measured=None if end is None else between(seen_at[n][-1], end))
    res['arm_lag_mm'] = dict(set=list(named['lag_mm']) if 'lag_mm' in named else None, measured={s: np.round(np.max([x for x, u in zip(R['lag'], t) if start_of[s][0] <= u <= start_of[s][1]] or [[0.] * 3], axis=0), 2).tolist() for s in ('leg1', 'leg2') if s in start_of})
    plan_at = [j['t_start'] for j in live['jobs'] if j['name'] == 'nominal plan' and j.get('t_start') is not None]; checked = live['row_check'] if isinstance(live['row_check'], dict) else {}
    late_one = live.get('late_picture') or {}; late_one = late_one if 'W' in late_one and late_one['W'] == live.get('first_estimate') else {}      # accepted: its pose is the one that the run went on with (the log names a refused one, too). The late picture before stage 1: stand and part pose of the row check are of its tick, and first_estimate is its pose
    if isinstance((live.get('late_picture') or {}).get('setting'), dict) and 'stage1' in start_of and not late_one:      # the driver cannot do this; if it ever does, the rows were checked with a pose that nobody can name
        res['invalid'] = '; '.join(x for x in (res.get('invalid'), 'late picture: the setting is on and stage 1 was played, but the log holds no accepted pose of it') if x); C['0 valid: settings of the run as registered'] = False
    res['stage1_body_mm'] = dict(since='late picture' if late_one else 'plan', measured=between(float(late_one.get('t_picture', plan_at[0])), start_of.get('leg1', (t[-1],))[0]) if plan_at and 'stage1' in start_of else None, room_of_the_row_check=float(np.min([checked.get(g, -np.inf) - RULE_MM[g] for g in ('part_wall', 'part_shelf', 'part_other_rack')])))      # np.min: a value that is no number stays one, min of Python would skip it
    P = np.array(R['pel']); res['body_shift_mm'] = round(float(1e3 * np.linalg.norm(P[:, :3] - P[0, :3], axis=1).max()), 2)      # places are only in the film
    turned_by = lambda quats: np.degrees((Rot.from_quat(quats[0]).inv() * Rot.from_quat(quats)).magnitude()); film_turn = float(turned_by(P[:, 3:]).max()); tick = (log.get('first_step') or {}).get('t'); tick = None if tick is None else float(tick)
    res['take_over'] = dict(tick_s=tick, event_rest_s=first.get('rest'), first_film_row_s=float(t[0]), film_later_ms=None if tick is None else round(1e3 * float(t[0] - tick), 1), turn_from_the_film_deg=round(film_turn, 4), turn_at_s=None, no_word='')
    try: s_, quats, behind = attitude_since(run, tick, t0, T, Q[:, [free + 4, free + 5, free + 6, free + 3]], run_end); x = turned_by(quats); res['body_turn_deg'] = round(float(x.max()), 3); res['take_over'].update(last_row_from_the_film_ms=behind, turn_deg=round(float(x.max()), 4), turn_at_s=round(float(s_[x.argmax()]), 3))
    except ValueError as e: quats, res['body_turn_deg'] = P[:, 3:], None; res['take_over'].update(turn_deg=None, no_word=no_end if run_end is None and str(e) == 'end of the run not known' else str(e))
    C['6 body turn < 0.5 deg, shift < 3 mm'] = res['body_turn_deg'] is not None and bool(res['body_turn_deg'] < TURN_DEG and res['body_shift_mm'] < SHIFT_MM)
    if res['body_turn_deg'] is None: no_word('6 body turn < 0.5 deg, shift < 3 mm', res['take_over']['no_word'])
    v = by_axis(quats); waist = [int(m.joint('waist_%s_joint' % n).qposadr[0]) for n in ('yaw', 'roll', 'pitch')]; w = 1e3 * (Q[rows][:, waist] - Q[rows[0], waist])
    res['body_turn_by_axis'] = dict(axes=['roll', 'pitch', 'vertical'], end_deg=np.round(v[-1], 3).tolist(), end_total_deg=round(float(np.linalg.norm(v[-1])), 3), largest_deg=np.round(np.abs(v).max(axis=0), 3).tolist(),
                                    waist=['yaw', 'roll', 'pitch'], waist_end_mrad=np.round(w[-1], 2).tolist(), waist_largest_mrad=np.round(np.abs(w).max(axis=0), 2).tolist())      # reported, no criterion
    res['true_in_leg_mm'] = {s: {k: round(float(min(x for x, n in zip(R[k], part_of) if n == s)), 2) for k in ('part_rack', 'hand_rack')} for s in ('leg1', 'leg2') if s in part_of}
    end = max([x['t0'] + x['t'][-1] for x in live['played'] if x['seg'] == 'leg2' and x['t']], default=np.inf); still = bool(t[-1] - end >= STILL_S - np.median(np.diff(T)) - 1e-6)      # standstill since the last row of leg 2; the record has one row per 0.04 s
    front = np.array(R['front']); res['front_depth_end_mm'] = round(1e3 * float(front[-1]), 1); last = t >= t[-1] - STILL_S - 1e-6
    res['ordered_slot'] = slot; res['place_mm'] = {k: round(min(x[k] for x, n in zip(R['inside'], last) if n), 1) for k in walls}      # smallest distance of the part to each wall of the ordered slot during the last second; negative = on the other side
    C['7 full depth in the ordered slot %s reached and held for %.1f s' % (slot, STILL_S)] = min(res['place_mm'].values()) > 0 and live['state'] == 'done' and bool(np.all(front[last] >= FULL - FULL_TOL)) and still
    if 'leg2' in unusable and live['state'] == 'done' and min(res['place_mm'].values()) > 0 and bool(np.all(front[last] >= FULL - FULL_TOL)): no_word(next(k for k in C if k.startswith('7 ')), 'judged without a part of the record that has no usable time or pose: leg2')      # its end is not known, so the standstill is not; everything else was measured
    law = live.get('takeover_law'); law = law if of_the_law(law) else None; fixed = slots_of(live); slot = {id(j): j['slot_s'] if number(j.get('slot_s')) and np.ndim(j['slot_s']) == 0 else fixed.get(j['name']) or np.inf for j in live['jobs']}      # a calculation without a slot is judged by the one it had to have; where that is missing, too, nobody can call it late. Both have no word below
    done, law_done = timetable([dict(j, slot_s=slot[id(j)]) for j in live['jobs']], live.get('rest_fits', []), law) if all(number(j.get('t_start')) and (j['wall_s'] is None or number(j['wall_s'])) for j in live['jobs']) and number(live.get('rest_fits', [])) and (law is None or number(law)) else ([None] * len(live['jobs']), np.inf); res['done_s'] = {j['name']: None if d is None else round(d, 3) for j, d in zip(live['jobs'], done)}      # one processor does all of them
    res['late'] = [j['name'] for j, d in zip(live['jobs'], done) if j.get('late') is not False or d is None or not d <= slot[id(j)] or (j['wall_s'] is not None and not j['wall_s'] > 0)] + ([LAW_JOB] if live.get('takeover_late') != '' or law is None or not number(law) or not law_done <= law[1] or law[2] <= 0 else []) + ([] if live.get('rest_fits') else ['head pictures: no computing times']) + (['head pictures: computing time not above 0'] if number(live.get('rest_fits', [])) and any(s <= 0 for _, s in live.get('rest_fits') or []) else []); res['waiting_times_s'] = live['waits']; res['fingers'] = live['fingers']; C['8 no late computing time, exact mode'] = not res['late'] and live['late'] == 'refuse'
    res['other_slots'] = other_slots(live)
    if res['other_slots'] and C['8 no late computing time, exact mode']: no_word('8 no late computing time, exact mode', '; '.join(res['other_slots']))      # a time that is late even so stays NOT PASSED
    if not live['jobs'] and C['8 no late computing time, exact mode']: no_word('8 no late computing time, exact mode', 'no calculation in the log')
    old = load('inhand_dock.json')['in_hand'] if os.path.isfile(os.path.join(run, 'inhand_dock.json')) else dict(ok=None, reason='no record')
    res['older_estimate'] = old['reason']; C['9 older estimate not computed (its time is not judged)'] = old['ok'] is False and str(old['reason']).startswith('not computed')
    dock = next((j for j in live['jobs'] if j['name'] == JOBS[0]), None); res['first_calculation_s'] = None if dock is None else dock.get('t_start'); begin = {x['seg']: x['t0'] for x in live['played'] if x['t']}; res['range_in_stage1'] = None
    def held(q):                                     # part in the frame of the wrist
        d.qpos[:] = q; mj.mj_kinematics(m, d); A = np.eye(4); X = d.xmat[wid].reshape(3, 3); A[:3, :3] = X.T @ d.xmat[pid].reshape(3, 3); A[:3, 3] = X.T @ (d.xpos[pid] - d.xpos[wid]); return A
    res['slip'] = slip_in_the_hand(T, lambda i: held(Q[i]), hull, None if dock is None else dock.get('t_start'), audit['carry'])
    turn = live['turn'] if 'turn' in live else TURN_UP_TO_F1; readable = isinstance(turn, dict) and all(number(turn.get(k)) for k in ('axis', 'point_m', 'deg')) and number(turn.get('shift_m', 0.))
    since = None if dock is None or dock.get('t_start') is None else late_one.get('t_picture', dock['t_start']); unseen = since is not None and not (number(since) and np.abs(T - since).min() <= ROW_GAP_S)      # a time without a film row: the true pose at the picture is not known
    if readable and live.get('first_estimate') is not None and since is not None and not unseen and 'stage1' in begin:      # from the picture to the start of leg 1; from then on the later picture counts
        since = float(since)
        k0 = int(np.abs(T - since).argmin()); W0 = [held(Q[i]) for i in range(k0, len(T)) if T[i] <= begin.get('leg1', np.inf)]; n = max(int(np.searchsorted(T[k0:], begin['stage1'])), 1)
        value, checked = checked_range(np.array(live['first_estimate'], float), W0[0], W0, hull, turn); at_start = checked_range(np.array(live['first_estimate'], float), W0[0], W0[:n], hull, turn)[0]
        rows = live['row_check'] if isinstance(live['row_check'], dict) else {}; left = [rows.get(g, -np.inf) - RULE_MM[g] for g in ('part_wall', 'part_shelf', 'part_other_rack')]      # what the row check of this run leaves
        E = np.array(live['first_estimate'], float) - W0[0]; wrong = 1e3 * np.linalg.norm(hull @ E[:3, :3].T + E[:3, 3], axis=1).max()      # farthest point of the part, estimate against the true pose at that picture
        res['range_in_stage1'] = dict(error_of_the_estimate_mm=round(float(wrong), 2), value={k: round(v, 2) for k, v in value.items()}, before_stage1={k: round(v, 2) for k, v in at_start.items()}, limit=dict(RANGE, farthest_point_mm=round(float(np.min([RANGE['farthest_point_mm'], *left])), 2)), turn_checked_deg=checked, age_at_the_start_s=round(begin['stage1'] - since, 2), picture='late' if late_one else 'first')
    x = res['range_in_stage1']; C['10 part inside the range that was checked for stage 1'] = x is not None and x['turn_checked_deg'] >= RANGE['turn_deg'] and all(x['value'][k] <= v for k, v in x['limit'].items())
    ten = '10 part inside the range that was checked for stage 1'
    if not readable: no_word(ten, 'the turn of the part that the program checked is not readable in the log: %s' % str(turn)[:80])
    elif live.get('first_estimate') is not None and not number(live['first_estimate']): no_word(ten, 'the first estimate of the part pose in the log is no number')
    elif unseen: no_word(ten, 'no film row at the time of the picture: %s s' % since)
    elif [n for n in unusable if n in ('stage1', 'leg1')] and not (x is not None and (x['turn_checked_deg'] < RANGE['turn_deg'] or any(x['before_stage1'][k] > v for k, v in x['limit'].items()))):      # out of the range before stage 1 already: measured
        no_word(ten, 'judged without a part of the record that has no usable time or pose: ' + ', '.join(n for n in unusable if n in ('stage1', 'leg1')))
    res['head_picture_fits'] = len(live['rest_fits']) if isinstance(live.get('rest_fits'), list) else None      # reported, no criterion: fits that the log does not hold cannot be late here; the driver judges the list in its memory
    step = float(np.median(np.diff(T))); holes = lambda g: int(sum(max(0, np.ceil(x / step - 1e-3) - 1) for x in g)); res['film_since_the_take_over'] = dict(rows=len(t), missing=holes(np.diff(np.r_[t0, t])), largest_step_s=round(longest, 4))
    res['film_before_the_take_over'] = None          # reported, no criterion: rows that the film lacks between the first picture and the take-over. Criterion 3 asks for every row only from the take-over on
    if dock is not None and number(dock.get('t_start')) and dock['t_start'] <= t0:
        g = np.diff(np.r_[dock['t_start'], T[(T >= dock['t_start']) & (T <= t0 + 1e-6)], t0]); res['film_before_the_take_over'] = dict(from_s=float(dock['t_start']), to_s=float(t0), rows=len(g) - 1, missing=holes(g), largest_step_s=round(float(g.max()), 4))
    res['digit_force'] = audit['carry'].get('digit_force')                   # reported, no limit: largest sum of the contact forces of each digit on the part, net force at that moment, time
    res['feet'] = {}                                 # reported, no criterion: movement of each foot since the take-over, at the end and at most
    for n, x in feet.items():
        turn = np.array([np.degrees(Rot.from_matrix(r @ x[0][0].T).as_rotvec()) for r, _ in x]); slip = np.array([1e3 * (p[:2] - x[0][1][:2]) for _, p in x]); s = max(float(t[-1] - t[0]), 1e-9)
        res['feet'][n] = dict(yaw_end_deg=round(float(turn[-1, 2]), 4), turn_end_deg=round(float(np.linalg.norm(turn[-1])), 4), turn_max_deg=round(float(np.linalg.norm(turn, axis=1).max()), 4), yaw_deg_per_s=round(float(turn[-1, 2]) / s, 5),
                              slip_end_mm=np.round(slip[-1], 3).tolist(), slip_max_mm=round(float(np.linalg.norm(slip, axis=1).max()), 3), slip_mm_per_s=round(float(np.linalg.norm(slip[-1])) / s, 4), seconds=round(s, 2))
    kept = {}                                        # wrist pictures of the record: the same arrays as at the fit? reported, no criterion
    try:
        with np.load(os.path.join(run, 'run_b_pictures.npz')) as z: kept = {k: z[k] for k in z.files}
        res['picture_file'] = 'readable'
    except Exception as e: kept, res['picture_file'] = {}, 'NOT READABLE: %s: %s' % (type(e).__name__, str(e)[:80])      # no file, or one that a full disk cut off; the criteria do not need it
    res['wrist_pictures'] = [dict(picture=x['picture'], t_picture=x['t_picture'], same_as_at_the_fit='sha256' in x and 'depth_%d' % i in kept and picture_checksum(kept['depth_%d' % i], kept['joints_%d' % i]) == x['sha256'])
                             for i, x in enumerate(live.get('wrist_pictures', []))]
    good = [x['t_picture'] for x in res['wrist_pictures'] if x['same_as_at_the_fit']]; res['estimates_without_their_picture'] = [e['t_picture'] for e in live['estimates'] + ([late_one] if late_one else []) if e['t_picture'] not in good]
    if live.get('first_estimate') is not None and not any(x['picture'] == 'first' and x['same_as_at_the_fit'] for x in res['wrist_pictures']): res['estimates_without_their_picture'].insert(0, 'first')
    res['phases'] = [e[:2] for e in live['events']]; res['computing_times_s'] = {j['name']: [j['wall_s'], j.get('slot_s')] for j in live['jobs']}; res['row_check'] = live['row_check']
    have = [j for j in live['jobs'] if 'load' in j]; res['computer'] = dict(largest_load=max([j['load'] for j in have], default=None), least_free_gb=min([j['free_gb'] for j in have], default=None), numpy_huge_pages=live.get('numpy_huge_pages'), nice=live.get('nice')); res['stage1_start'] = live.get('stage1_start')
    res['planned_margins_mm'] = {x['seg']: x.get('margins_mm') for x in live['played']}; res['rest_at_stop'] = live['rest_at_stop']; res['end'] = audit['stop']; res['start_conditions'] = live.get('start_conditions'); res['before_row_0'] = live.get('moved_before_row_0', []); res['waist_added'] = dict(setting=live.get('waist_law', 'off'), **(live.get('waist_added') or {}))
    res['hand_reserve_mm'] = {}                      # reported only: what the drift rule (run_b_flow.drift_ok) left for the hand when the leg was accepted
    for n in (1, 2):
        far = (res['planned_margins_mm'].get('leg%d' % n) or {}).get('hand')
        if far is None or not run_rule: res['hand_reserve_mm']['leg%d' % n] = None; continue
        terms = dict(fixed_mm=HAND_OFFSET_MM, measurement_mm=HAND_ERR_MM, body_mm=body_of(run_rule, n, 'hand'), lag_mm=lag_of(run_rule, 'hand')); res['hand_reserve_mm']['leg%d' % n] = dict(distance_mm=round(far, 3), **terms, left_mm=round(far - sum(terms.values()), 3))
    far = (audit['carry'].get('dev_thresholds') or {}).get('lost_dist_m'); res['part_held'] = dict(held=not lost if isinstance(lost, bool) else None, source='true record of the simulation (audit.json, carry.lost_part, every step)', lost_beyond_m=far)
    res['shelf_bend'] = [dict(leg=x.get('leg'), t_picture=x.get('t_picture'), rule=x.get('rule'), text=bend_text(x.get('fit'))) for x in rack.get('records') or []]      # reported only, one entry per rack fit of the run
    if registration is None and passed(C): no_word('0 valid: settings of the run as registered', 'no registration given to the evaluation: the settings of this run were compared with nothing')      # every other criterion passes. Without this a log with nothing but the places of r2 would be PASSED; with anything missing or broken the words stay as they are
    absent = ['end_kind'] * ('end_kind' not in live) + ['errors'] * (res['errors'] == 'NOT RECORDED') + ['audit.json: ' + k for k in gone]      # what else a criterion needs and the record does not hold, also when that criterion is NOT PASSED for another reason
    if live['state'] == 'done':                      # a refusal ends the chain early: then these need not be there
        rows_, fits = live['row_check'] if isinstance(live['row_check'], dict) else {}, live.get('rest_fits')
        absent += ['%s of %s' % (k, j['name']) for j in live['jobs'] for k, there in (('t_start', number(j.get('t_start'))), ('wall_s', number(j.get('wall_s'))), ('late', isinstance(j.get('late'), bool))) if not there]
        absent += [k for k, there in (('takeover_late', isinstance(live.get('takeover_late'), str)), ('takeover_law', live.get('takeover_law') and number(live['takeover_law'])), ('rest_fits', fits and number(fits)), ('first_estimate', number(live.get('first_estimate'))), *(('row_check: ' + g, number(rows_.get(g))) for g in ('part_wall', 'part_shelf', 'part_other_rack'))) if not there]
    res['not_recorded'] = absent; res['first_missing'] = next(iter(res['missing_in_the_record'] + unusable + ['%s: %s' % (k.split()[0], res['no_word'][k]) for k, v in C.items() if v is None] + absent), '')      # first entry that a criterion needs and the record does not hold, '' when nothing is missing
    res['criteria'] = C; res['all'] = passed(C); res['control_tick'] = CONTROL_TICK
    return res


def same_walk(run, reference, until):
    """Sensors and torques of every step and the true state of the film rows of two runs, compared bit by bit up to the time `until`. Stage 1 is a path for the stand of the reference."""
    first, rows, away = [], {}, {}
    for name, keys in (('bus.npz', ('sensors', 'ctrl')), ('trajectory.npz', ('qpos',))):
        a, b = (np.load(os.path.join(p, name)) for p in (run, reference)); ta, tb = (z['time'] if name == 'trajectory.npz' else np.arange(len(z['sensors'])) * float(z['dt']) for z in (a, b)); n = int(np.sum(tb <= until + 1e-9))
        if np.sum(ta <= until + 1e-9) != n or n == 0 or tb[-1] < until - .05 or not np.array_equal(ta[:n], tb[:n]): return dict(identical=False, until_s=until, first_difference_s=None, reason='%s: other times or too short' % name)
        for k in keys:
            x, y = a[k][:n], b[k][:n]; rows[k] = n
            if x.shape != y.shape: return dict(identical=False, until_s=until, first_difference_s=None, reason='%s: other size' % k)
            other = np.flatnonzero((x.reshape(n, -1) != y.reshape(n, -1)).any(1)); first += [float(ta[other[0]])] if len(other) else []; away[k] = float(np.abs(x - y).max())
            if k == 'qpos': stand = 1e3 * (x[-1, :3] - y[-1, :3]); turn = float(np.degrees((Rot.from_quat(x[-1, [4, 5, 6, 3]]) * Rot.from_quat(y[-1, [4, 5, 6, 3]]).inv()).magnitude()))
    return dict(identical=not first, until_s=until, first_difference_s=min(first, default=None), rows=rows, largest_difference=away, pelvis_difference_mm=np.round(stand, 3).tolist(), pelvis_turn_deg=round(turn, 4))


def live_start(res):
    s = res['stage1_start']
    return 'NO RECORD' if not s else 'part pose %.2f s old; wrist against the feet %.2f / %.2f mm/s, mean gyro %.3f deg/s; stand moved since the plan by %s mm, %.3f deg' % (
        s['wrist_estimate_age_s'], *s['rest']['wrist_mm_s'], s['rest']['gyro_deg_s'], np.round(1e3 * np.array(s['base_shift'][:3]), 2).tolist(), np.degrees(np.linalg.norm(s['base_shift'][3:])))


def main(argv):
    try: res = judge(os.path.abspath(argv[1]), argv[4] if len(argv) > 4 else None); res['walk'] = None      # argv[4]: text of the registration
    except Exception as e:                           # not a run B, a record that cannot be read, or an error of this program: no criterion was judged
        why = '%s: %s' % (type(e).__name__, e)
        with open(argv[2], 'x') as f: json.dump(dict(criteria={'0 the record can be judged': None}, no_word={'0 the record can be judged': why}, all=False, not_judged=why, first_missing=why), f, indent=1)
        print('NO WORD on any criterion, the record could not be judged (so the run has not passed): ' + why); print('FIRST MISSING ENTRY: ' + why); print('ALL False'); return 1
    try:
        if len(argv) > 3 and res['first_calculation_s'] is not None: res['walk'] = same_walk(argv[1], argv[3], res['first_calculation_s'])      # argv[3]: folder of the run whose stand stage 1 was planned for
    except Exception as e: not_to_the_end(res, 'the walk of the reference run could not be compared: %s: %s' % (type(e).__name__, e))
    said = io.StringIO()                             # shown after the file is written: an error while the lines are made has to stand in the file, too
    try:
        with contextlib.redirect_stdout(said): report(res)
        text = json.dumps(res, indent=1, default=float)
    except Exception as e:                           # nothing is certain about the rest of res then: only the words are kept
        res = {k: res.get(k) for k in ('criteria', 'no_word', 'first_missing', 'invalid')}; res['criteria'] = {k: None if v is None else yes(v) for k, v in res['criteria'].items()}
        not_to_the_end(res, 'the report could not be written: %s: %s' % (type(e).__name__, e)); text = json.dumps(res, indent=1); said = io.StringIO('INVALID RUN: %s\n%sALL False\n' % (res['invalid'], ''.join('%-95s %s\n' % (k, word(res, k)) for k in res['criteria'])))
    with open(argv[2], 'x') as f: f.write(text)
    print(said.getvalue(), end=''); return 0 if res['all'] is True else 1


def not_to_the_end(res, why):
    """An error of this program after the criteria were judged: what was judged stays, but the run is INVALID and has not passed."""
    end = '0 the evaluation ran to its end'; res['invalid'] = '; '.join(x for x in (res.get('invalid'), 'error of the evaluation: ' + why) if x); res['all'] = False
    res['criteria'], res['no_word'], res['first_missing'] = dict(res['criteria'], **{end: None}), dict(res.get('no_word') or {}, **{end: why}), res.get('first_missing') or '0: ' + why


def word(res, k):
    v = res['criteria'][k]; return 'PASS' if yes(v) else 'NOT PASSED' if v is not None else 'NO WORD (so the run has not passed): ' + res['no_word'][k]


def report(res):
    """The lines for the reader."""
    if res.get('invalid'): print('INVALID RUN: ' + ('' if res['invalid'].startswith(('late picture: ', 'error of the evaluation: ')) else 'the settings are not those of the registration: ') + res['invalid'])
    for k, v in res['criteria'].items():
        print('%-95s %s' % (k, word(res, k) + (': ' + OUTSIDE if k.startswith('10 ') and v is not None and not v and res['range_in_stage1'] else '')))
    for x in res['pictures']:
        print('picture at %.3f s (leg %d): error of the estimate %.2f mm; drift of the part after it: %s (the row with the LEAST ROOM to the allowance, not the largest drift); largest true drift of its outer points, the largest value over all film rows since the picture (up to the next picture or the end of the record), %.2f mm, %.2f s after the picture (allowed then %.2f mm); sideways or down alone against the same budget: %+.2f mm' % (
            x['t_picture'], x['leg'], x['error_of_the_estimate_mm'], x['worst_point_then'], *(x['largest_drift'][k] for k in ('mm', 'after_s', 'allowed_then_mm')), x['sideways_or_down_above_budget_mm']))
        print('     sideways or down from the ESTIMATED pose, against the allowance of the planner (a + b x time): %+.2f mm%s' % (x['planner_allowance_exceeded_mm'], '' if x['planner_allowance_exceeded_mm'] <= 0 else '   ALLOWANCE EXCEEDED'))
    x = res['take_over']; behind = x.get('last_row_from_the_film_ms'); source = 'the attitude at 1 kHz' + ('' if behind is None else ', the last row from the film, %.0f ms behind the last 1 kHz state' % behind)
    print('take-over: the program gave its first own leg torque at %s s, event "rest" at %s s, first film row %.3f s (%s ms later). Largest turn of the body since then: %s; from the film rows alone %.4f deg' % (
        'NO RECORD' if x['tick_s'] is None else '%.3f' % x['tick_s'], x['event_rest_s'], x['first_film_row_s'], x['film_later_ms'], 'NO WORD, ' + x['no_word'] if x['turn_deg'] is None else '%.4f deg at %.3f s, from %s' % (x['turn_deg'], x['turn_at_s'], source), x['turn_from_the_film_deg']) + '. The shift of the body, %.2f mm, is in the film only and counts from its first row' % res['body_shift_mm'])
    x = res['body_turn_by_axis']; print('body turn since the take-over by axis (reported, no limit): at the end total %.3f deg, roll %+.3f, pitch %+.3f, about the vertical %+.3f; largest %.3f / %.3f / %.3f (from %s)' % (x['end_total_deg'], *x['end_deg'], *x['largest_deg'], 'the film rows alone' if res['take_over']['no_word'] else source))
    print('waist since the take-over (reported): at the end roll %+.2f mrad, pitch %+.2f mrad, yaw (commanded) %+.1f mrad; largest roll %.2f, pitch %.2f' % (*x['waist_end_mrad'][1:], x['waist_end_mrad'][0], *x['waist_largest_mrad'][1:]))
    for s, x in res['true_in_leg_mm'].items():
        y = res['planned_margins_mm'].get(s); believed = 'NOT RECORDED' if not y else 'part to shelf / divider / opposite wall %s, hand %s mm' % tuple(' / '.join('-' if y.get(k) is None else '%.2f' % y[k] for k in ks) for ks in (('part_z-', 'part_y-', 'part_y+'), ('hand',)))
        print('distances in %s: %s %s; true, to both racks and all other parts: part %.2f, hand %.2f mm (80 = that or more). Not the same definition: believed over the planned rows to these sides, true over all rows of the record from the start of this leg to the start of the next one or the end' % (s, 'the program calculated with the smaller distance of planner and picture for each side (the planner alone: record of the rack check)' if res.get('rack_refuses') else 'the program believed', believed, x['part_rack'], x['hand_rack']))
    for k, x in (res['start_conditions'] or {}).items(): print('condition of the registration, %-24s %s: %s' % (k, 'MET' if x['ok'] else 'NOT MET', ', '.join('%s %s' % (a, b) for a, b in x.items() if a != 'ok') + (A_SAYS if k == 'a_for_this_height' else '')))
    if res['start_conditions'] is None: print('conditions of the registration: NO RECORD')
    out = lambda have, plan: [] if not have or not plan else ['%s: planned %.2f mm, measured %.2f mm' % (w, b, a) for w, a, b in zip(('towards the shelf', 'towards the divider', 'towards the opposite wall'), have, plan) if a > b]
    for k, x in res['body_motion_mm'].items():
        print('body motion of %s, towards shelf / divider / opposite wall (reported): plan value %s mm, measured %s' % (k, x['set'], 'not played' if x['measured'] is None else '%s mm (farthest point %.2f)' % (x['measured'][:3], x['measured'][3])))
        for y in out(x['measured'], x['set']): print('ASSUMPTION EXCEEDED: body motion of %s %s' % (k, y))
    for k in ('leg1', 'leg2'):
        x = res['arm_lag_mm']['measured'].get(k)
        if x is None: print('arm behind its command in %s: not played' % k); continue
        print('arm behind its command in %s, same sides (reported): plan value %s mm, measured %s mm' % (k, res['arm_lag_mm']['set'], x))
        for y in out(x, res['arm_lag_mm']['set']): print('ASSUMPTION EXCEEDED: lag of the arm in %s %s' % (k, y))
    for x in res['before_row_0']:
        side = lambda d: ' / '.join('%.2f' % d[k] for k in ('part_z-', 'part_y-', 'part_y+'))
        print('part between picture and row 0 of leg %d, towards shelf / divider / opposite wall (reported): %s mm%s' % (x['leg'], side(x['part_mm']), '' if 'left_mm' not in x else '; body motion allowed for %s, reserve of the drift rule %s, left %s' % tuple(side(x[k]) for k in ('body_mm', 'reserve_mm', 'left_mm'))))
    x = res['waist_added']; acted = x.get('calls', 0) > 1 and max(x['roll_nm'], x['pitch_nm']) > 0.
    if x['setting'] != 'off' or acted: print('waist law %s (reported): %s' % (x['setting'], 'largest added torque roll %.2f Nm, pitch %.2f Nm, %d ticks' % (x['roll_nm'], x['pitch_nm'], x['calls']) if acted else 'SET, BUT IT DID NOT ACT'))
    x = res['stage1_body_mm']; print('stage 1, body motion since the %s (reported, no rule): %s; room that the row check left: %.1f mm' % (x['since'], 'not played' if x['measured'] is None else '%s mm, farthest point %.2f mm' % (x['measured'][:3], x['measured'][3]), x['room_of_the_row_check']))
    x, y = res['film_before_the_take_over'], res['film_since_the_take_over']; print('record of this run (reported): film rows missing %s before the take-over (from the first picture on) and %d after it (0 and 0 expected); fits of head pictures in the log: %s; registration: %s' % (
        'NOT KNOWN' if x is None else x['missing'], y['missing'], 'NOT RECORDED' if res['head_picture_fits'] is None else res['head_picture_fits'], 'sha256 ' + res['registration_sha256'][:16] if res.get('registration_sha256') else 'NONE, so this run cannot be PASSED'))
    print('ordered slot %s, smallest distance of the part to its walls during the last second (mm, negative = on the other side): %s' % (res['ordered_slot'], res['place_mm']))
    if 'slots_against_the_registration' in res: print('source and target slot against the registration: ' + res['slots_against_the_registration'])
    for x in res.get('target_jumps') or []: print('ARM TARGET JUMPS (criterion 4 is not passed): ' + x)
    for x in res.get('rows_not_as_planned') or []: print('PLAYED ROWS AGAINST THE PLAN (criterion 4): ' + x)
    if res['missing_in_the_record']: print('MISSING IN THE RECORD: ' + ', '.join(res['missing_in_the_record']))
    if res.get('first_missing'): print('FIRST MISSING ENTRY: ' + res['first_missing'])
    print('kind of the refusal according to the driver: %s; processors of the policy process: %s' % (res['end_kind'] or 'no refusal', res['processors']))
    if res['errors']: print('ERRORS DURING THE RUN: %s' % res['errors'])
    x = res['computer']; print('computer at the starts of the calculations (reported; the slots were measured in a certain range, see the registration): largest load %s, least free memory %s GB, numpy with huge pages: %s, nice %s' % tuple(x.values()))
    print('solver warnings %s; contacts counted at %s steps; largest movement of another part since the start of the run, the pick included (reported, no limit): %s mm' % (res['solver_warnings'], res['contact_steps'], res['other_parts_moved_mm']))
    print('computing time: ' + res['control_tick'])
    print('older part pose estimate: %s' % res['older_estimate'])
    f = res['fingers']; print('finger hold of the carry: %s' % ('no record' if f is None else 'error: ' + f['error'] if 'error' in f else 'largest change since the take-over: target %.4f rad, feed-forward %.4f Nm (0 expected), %d ticks' % (f['largest_target_change_rad'], f['largest_feed_forward_change_nm'], f['ticks'])))
    f = res['digit_force']; print('largest force of each digit on the part (reported, no limit; sum of the contact forces, net force at that moment): %s' % (
        'NO RECORD' if not f else '; '.join('%s %.1f N, net %.1f N, at %s s' % (k, v['largest_sum_n'], v['net_then_n'], v['t_s']) for k, v in f.items())))
    for n, x in res['feet'].items(): print('%s foot since the take-over (reported, no limit): turn about the vertical %+.3f deg (%.4f deg/s), whole turn %.3f deg; slip %s mm along x, y (%.3f mm/s)' % (n, x['yaw_end_deg'], x['yaw_deg_per_s'], x['turn_end_deg'], x['slip_end_mm'], x['slip_mm_per_s']))
    w = res['wrist_pictures']; print('file of the wrist pictures: %s; pictures in the log: %d, of these unchanged in the file since the fit: %d; estimates without their picture: %s' % (res['picture_file'], len(w), sum(x['same_as_at_the_fit'] for x in w), res['estimates_without_their_picture'] or 'none'))
    x = res['range_in_stage1']; print('part in the hand from the %s wrist picture to the start of leg 1: %s' % (('first', 'NO RECORD') if x is None else (x['picture'], 'error of that estimate against the true pose (reported) %.2f mm; ' % x['error_of_the_estimate_mm'] + '; '.join('%s %.2f, until the start of stage 1 %.2f, limit %.1f' % (k, x['value'][k], x['before_stage1'][k], v) for k, v in x['limit'].items()))))
    w = res['walk']; print('walk against the reference run: %s' % ('NOT COMPARED' if w is None else 'identical bit by bit up to the first calculation of run B at %.3f s (rows %s)' % (w['until_s'], w['rows']) if w['identical'] else
        'OTHER STAND THAN PLANNED: %s' % {k: v for k, v in w.items() if k != 'identical'}))
    print('start of stage 1: %s' % (live_start(res),))
    print('front depth at the end %.1f mm; %s' % (res['front_depth_end_mm'], {k: res[k] for k in LIM}))
    for k, x in res['smallest_in_the_last_row'].items(): print('%s: the smallest value is the LAST ROW of the record and the gap was still getting smaller: %.2f mm, %.2f s earlier %.2f mm. So it is the smallest value UP TO THE END OF THE RECORD, not a final one' % (k, x['now_mm'], x['before_s'], x['before_mm']))
    for s, x in res['hand_reserve_mm'].items():
        print('reserve of the planner for the hand in %s (reported): %s' % (s, 'NOT RECORDED (leg not played, or no distance or no drift rule in the log)' if x is None else 'smallest distance %.3f mm%s - %.1f fixed - %.1f error of the measurement - %.1f largest body motion - %.1f largest lag of the arm = %.3f mm left' % (
            x['distance_mm'], ' (the smaller one of planner and picture)' if res.get('rack_refuses') else '', x['fixed_mm'], x['measurement_mm'], x['body_mm'], x['lag_mm'], x['left_mm'])))
    for x in res['shelf_bend']: print('rack fit of leg %s, picture at %s s (reported, no rule needs a measured bend): %s' % (x['leg'], x['t_picture'], x['text']))
    x = res['part_held']; print('part held to the end: %s. This is from the TRUE RECORD of the simulation, the program itself does not measure it. Lost means: farther than %s from the wrist at one step, or on the floor; a part that slips less counts as held, see the next line' % ({True: 'yes', False: 'NO, PART LOST'}.get(x['held'], 'NOT RECORDED'), 'NOT RECORDED' if x['lost_beyond_m'] is None else '%.2f m' % x['lost_beyond_m']))
    x = res['slip']; a, b, c = x['first_carry_step'], x['picture'], x['last_second']; print('movement of the part in the hand up to the end of the record at %.2f s (from the true record, reported, no limit): since the first step of the carry %s; since the picture at the feet gate %s; in the last second %s' % (x['end_s'],
        'NO RECORD' if a is None else '%.1f mm and %.1f deg (origin of the part, audit.json)' % (a['origin_mm'], a['turn_deg']), 'NO RECORD' if b is None else '(%.3f s, row %.2f s) %.2f mm at the outer point that moved most, %.2f deg' % (b['picture_s'], b['row_s'], b['farthest_mm'], b['turn_deg']),
        'NO RECORD' if c is None else '%.2f mm/s at the outer point that moved most, %.3f deg/s' % (c['farthest_mm_per_s'], c['turn_deg_per_s'])))
    print('largest step between two rows of the record since the take-over: %.4f s (limit %.4f)' % (res['largest_step_of_the_record_s'], ROW_GAP_S))
    x = res['film_before_the_take_over']
    if x and x['missing']: print('film between the first picture at %.3f s and the take-over at %.3f s (reported, no criterion): %d rows MISSING, %d there, largest step %.4f s' % (x['from_s'], x['to_s'], x['missing'], x['rows'], x['largest_step_s']))
    for rule, text in zip(OWN_SURFACE_MM, ('forearm, wrist, hand, upper arm and held part', 'held part', 'the two wrist pairs')):
        print('own links, collision shapes and visible meshes, %s (limit %.0f mm): %s' % (text, OWN_SURFACE_MM[rule], '; '.join('%s %s' % (s, 'more than 60 mm' if x['pair'][0] is None else '%.2f mm at %.2f s, %s / %s (%s)' % (x['least_mm'], x['t'], *x['pair'], x['kind'])) for s, x in res[rule].items())))
    print('NOT evaluated here: load of each foot and reserve of the soles (not in the record of the engine); distances only at 25 rows per second')
    ten = res['criteria']['10 part inside the range that was checked for stage 1']; print('ALL', res['all'], '  NOT PASSED: ' + OUTSIDE if ten is not None and not ten and res['range_in_stage1'] else '')


if __name__ == '__main__':
    sys.exit(main(sys.argv))
