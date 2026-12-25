"""Evaluation of one live run B (TRIM_RUN_B=1). python -B -m trimstack.run_b_judge RUN_FOLDER OUT.json     exit 0 only if every criterion holds. Needs TRIM_ROOT (scene model).
Reads the finished record only (simulator truth is allowed here): audit.json (contacts, counted by the engine at every step from the carry to the stop),
trajectory.npz (true state, 25 rows per second), insert_log.json (record of the driver), run_b_truth.json (true part pose at the state changes)."""
import functools, hashlib, sys, json, os, re
import numpy as np, mujoco as mj
from scipy.spatial import ConvexHull
from .run_b_wrist import picture_checksum
from .run_b_flow import drift_numbers
from .arm_fk import PART_BODY
from .run_b_live import REST_JOB, differences, held_part, logged, registered, timetable
from .own_links_v2 import OwnLinks
from .slot_plan import RULE_MM
from scipy.spatial.transform import Rotation as Rot
FULL, FULL_TOL, STILL_S = 0.462, 0.005, 1.0                          # front depth of the plan at full depth (m), allowed shortfall, standstill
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
SEGMENTS, JOBS = ('stage1', 'leg1', 'leg2'), ('dock wrist estimate', 'rest pose (all head pictures so far)', 'stage 1 row check', 'nominal plan', 'leg law table of stage 1', 'leg law table of the legs',
                                              'wrist estimate, picture 1', 'correction, leg 1', 'wrist estimate, picture 2', 'correction, leg 2')      # what the record of a run that ended with 'done' must hold
PATH = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint', 'waist_yaw_joint']


def slot_walls(m, d, slot):
    """Walls that enclose the ordered slot: name of the wall -> (axis, +1 or -1, position of its inner face in m). The part is inside when
    sign x (coordinate - position) is positive for every one of its points. Row and neighbours come from the scene description, the faces from the model."""
    with open(os.path.join(os.environ['TRIM_ROOT'], 'scene.json')) as f: racks = json.load(f)['racks']
    row = next([s for s in r['slots'] if s['row'] == q['row']] for r in racks for q in r['slots'] if q['id'] == slot and r['id'] == 'destination')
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


def judge(run, registration=None):
    """All results of one run; 'criteria' holds one True or False per criterion."""
    def load(n):
        with open(os.path.join(run, n)) as f: return json.load(f)
    audit, log = load('audit.json'), load('insert_log.json'); live = log.get('run_b')
    if live is None: raise ValueError('no run B record in insert_log.json: not a run with TRIM_RUN_B=1')
    if 'error' in live: raise ValueError('run B record in insert_log.json: %s' % live['error'])
    where = os.path.join(os.environ['TRIM_ROOT'], 'g1_free.xml'); m, held = model(where), the_held_part(load('order.json')['order'].get('source'), load('config.json').get('slot')); other = part_difference(m, held, m, PART_BODY); d = mj.MjData(m); z = np.load(os.path.join(run, 'trajectory.npz')); T, Q = z['time'], z['qpos']
    if 'turn' in live and not live['turn']: raise ValueError('the log of run B names no turn of the part in the hand (its place is empty)')      # logs up to f1 do not have this place
    if live.get('held_part') not in (None, held): raise ValueError('held part: %s in the log of run B, %s in the order' % (live['held_part'], held))      # logs up to f1 do not name it
    if not np.isfinite(T).all(): raise ValueError('trajectory.npz has times that are not finite')
    if Q.shape[1] != m.nq: raise ValueError('trajectory has %d values, the model %d' % (Q.shape[1], m.nq))
    if other: raise ValueError('%s is not the part of the planner (%s): %s' % (held, PART_BODY, other))
    links = own_links(where, held); B = lambda g: m.body(m.geom_bodyid[g]).name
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
    pid, wid, base = m.body(held).id, m.body('right_wrist_yaw_link').id, m.body('pelvis').id
    vis = [g for g in range(m.ngeom) if m.geom_bodyid[g] == pid and m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH]; pts = []
    for g in vis:
        k = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
        pts.append(v @ Rot.from_quat(m.geom_quat[g][[1, 2, 3, 0]]).as_matrix().T + m.geom_pos[g])
    pts = np.vstack(pts); hull = pts[ConvexHull(pts).vertices]; mj.mj_kinematics(m, d); slot = load('config.json')['transfer']; walls = slot_walls(m, d, slot); adr = [m.joint(n).qposadr[0] for n in PATH]
    first = {}
    for e in live['events']: first.setdefault(e[1], e[0])
    t0 = first.get('rest', live['events'][0][0]); rows = np.where(T >= t0 - 1e-6)[0]; R = dict(t=[], part_rack=[], hand_rack=[], own=[], front=[], inside=[], W=[], H=[], pel=[], follow=[], pair=[], surface=[], lag=[])
    longest = float(np.diff(np.r_[t0, T[rows]]).max()) if len(rows) else float('inf')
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
    t = np.array(R['t']); res, C = dict(held_part=held), {}
    def low(k):
        v = np.array(R[k]); i = int(v.argmin()); w = R['pair'][i][list(pairs).index(k)]; return dict(least_mm=round(float(v[i]), 2), t=round(float(t[i]), 2), pair=[w[1], w[2]], limit_mm=LIM[k])
    f = audit['carry']['faults']
    stop = str(audit['stop']); res['error_of_the_program'] = (OWN_ERROR.search(stop) or [''])[0]
    C['1 named end that fits the state, no error of the program'] = stop.startswith({'done': ('run B: end of leg 2 reached',), 'refused': ('FAILED: run B refused by name: ', 'run B stopped by name in the slot')}.get(live['state'], ('no such state',))) and not res['error_of_the_program']
    seen = {x['seg'] for x in live['played'] if x['t']} | {'estimate of leg %s' % e['leg'] for e in live['estimates']} | {j['name'] for j in live['jobs']}      # a check without its data must not pass
    rack = live.get('rack_check') or {}; res['rack_refuses'] = str(rack.get('setting')).startswith('refuse'); newest = {e['leg']: e['t_picture'] for e in live['estimates']}
    seen |= {'rack check of leg %s' % x['leg'] for x in rack.get('records') or [] if x.get('rule') == 0 and x.get('t_picture') == newest.get(x['leg'])}      # only the accepted check of the picture that this leg was corrected with
    res['missing_in_the_record'] = [n for n in SEGMENTS + ('estimate of leg 1', 'estimate of leg 2') + JOBS + (('wrist estimate, late picture',) if isinstance((live.get('late_picture') or {}).get('setting'), dict) else ()) + (('rack check of leg 1', 'rack check of leg 2') if res['rack_refuses'] else ()) if n not in seen] if live['state'] == 'done' else []
    res['end_kind'], res['processors'] = live.get('end_kind', 'NOT RECORDED'), live.get('processors')      # what the driver says about its refusal: rule, error or alarm, also when the text does not name a type
    res['errors'] = live.get('errors', ['NOT RECORDED'])                             # failed fits and missing pictures, also when a second picture was good
    C['1 named end that fits the state, no error of the program'] &= not res['missing_in_the_record'] and not res['errors'] and res['end_kind'] == dict(refused='rule').get(live['state'])
    res['solver_warnings'], res['contact_steps'], res['other_parts_moved_mm'] = audit.get('solver_warnings'), audit['carry'].get('ticks', 0), audit.get('neighbor_drift_mm')      # warnings: contacts can be missing then
    C['2 no contact with the racks or the floor, no foreign robot contact with the part, no left-arm contact, part not lost, no fall (every step)'] = all(v == 0 for v in f.values()) and not audit['carry']['lost_part'] and not audit['carry']['fall'] and res['solver_warnings'] == 0 and res['contact_steps'] > 0
    for k in LIM: res[k] = low(k)
    start = {x['seg']: x['t0'] for x in live['played'] if x['t']}; part_of = [max((s for s in start if start[s] <= x), key=start.get, default='before stage 1') for x in t]      # leg 1 lasts until leg 2 starts, with its standstill
    for rule, limit in OWN_SURFACE_MM.items():
        res[rule] = {s: (lambda i: dict(least_mm=round(float(R['surface'][i][rule][0]), 2), t=round(float(t[i]), 2), pair=list(R['surface'][i][rule][1:3]), kind=R['surface'][i][rule][3], limit_mm=limit))(
            min((i for i, x in enumerate(part_of) if x == s), key=lambda i: R['surface'][i][rule][0])) for s in dict.fromkeys(part_of)}
    res['largest_step_of_the_record_s'] = round(longest, 4); C['3 real distances (racks, other parts, own links)'] = longest <= ROW_GAP_S and all(res[k]['least_mm'] >= LIM[k] for k in LIM) and all(x['least_mm'] >= limit for rule, limit in OWN_SURFACE_MM.items() for x in res[rule].values())
    res['follow_mm'] = round(max(R['follow']), 2); C['4 wrist within %.0f mm of the played target' % FOLLOW_MM] = res['follow_mm'] <= FOLLOW_MM
    try: run_rule = drift_numbers(live['drift_rule']) if 'drift_rule' in live else {}
    except ValueError: run_rule = {}                 # not usable: INVALID by the comparison of the settings
    CREEP = (run_rule['b_mm_s'], run_rule['a_mm']) if run_rule else CREEP_R2
    if 'drift_rule' in live or registration is not None:      # the settings with which the run was started must be in its log and must be the registered ones: otherwise the run is INVALID. Only runs up to r2 have neither
        why = 'no registration given to the evaluation'
        if registration is not None:
            try:
                with open(registration, 'rb') as f: data = f.read()
                res['registration_sha256'] = hashlib.sha256(data).hexdigest(); named, ran = registered(data.decode()), logged(live)
                why = differences(named, ran)
            except (OSError, ValueError, KeyError, TypeError) as e: why = '%s: %s' % (type(e).__name__, e)
        res['invalid'] = why; C['0 valid: settings of the run as registered'] = not why
    W = np.array(R['W']); cr = []                    # drift of the part in the hand since each picture, largest over all outer vertices
    for e in live['estimates']:
        k = int(np.abs(t - e['t_picture']).argmin()); nxt = [x['t_picture'] for x in live['estimates'] if x['t_picture'] > e['t_picture']]; end = nxt[0] if nxt else t[-1]
        P0 = hull @ W[k][:3, :3].T + W[k][:3, 3]; est = np.array(e['W']); err = 1e3 * np.linalg.norm(hull @ est[:3, :3].T + est[:3, 3] - P0, axis=1).max()
        E0 = hull @ est[:3, :3].T + est[:3, 3]; ex, where, rule, plan = 0., None, 0., 0.      # reported only: rule = sideways or down alone, from the TRUE pose at the picture; plan = the same from the ESTIMATED pose, which is what the planner allows for
        for i in [i for i in range(k, len(t)) if t[i] <= end]:
            D = 1e3 * (hull @ W[i][:3, :3].T + W[i][:3, 3] - P0); room = D @ R['H'][i].T; v = int(np.linalg.norm(D, axis=1).argmax()); budget = CREEP[0] * (t[i] - t[k]) + CREEP[1]
            over = np.linalg.norm(D[v]) - budget; side_down = max(np.abs(room[:, 1]).max(), (-room[:, 2]).max()) - budget
            if where is None or over > ex:
                ex, where = over, dict(after_s=round(float(t[i] - t[k]), 2), total_mm=round(float(np.linalg.norm(D[v])), 2), sideways_mm=round(float(room[v, 1]), 2), down_mm=round(float(-room[v, 2]), 2), into_the_rack_mm=round(float(room[v, 0]), 2))
            rule = side_down if i == k else max(rule, side_down)
            A = 1e3 * (hull @ W[i][:3, :3].T + W[i][:3, 3] - E0) @ R['H'][i].T; a = max(np.abs(A[:, 1]).max(), (-A[:, 2]).max()) - budget; plan = a if i == k else max(plan, a)
        cr.append(dict(leg=e['leg'], t_picture=e['t_picture'], error_of_the_estimate_mm=round(float(err), 2), drift_above_budget_mm=round(float(ex), 2), worst_point_then=where, sideways_or_down_above_budget_mm=round(float(rule), 2), planner_allowance_exceeded_mm=round(float(plan), 2)))
    res['pictures'] = cr; C['5 drift of the part in the hand within %.1f mm/s x time + %g mm' % CREEP] = bool(cr) and all(x['drift_above_budget_mm'] <= 0 for x in cr)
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
    res['stage1_body_mm'] = dict(since='late picture' if late_one else 'plan', measured=between(float(late_one.get('t_picture', plan_at[0])), start_of.get('leg1', (t[-1],))[0]) if plan_at and 'stage1' in start_of else None, room_of_the_row_check=min((checked.get(g, -np.inf) - RULE_MM[g] for g in ('part_wall', 'part_shelf', 'part_other_rack'))))
    P = np.array(R['pel']); r0 = Rot.from_quat(P[0, 3:]).inv(); res['body_shift_mm'] = round(float(1e3 * np.linalg.norm(P[:, :3] - P[0, :3], axis=1).max()), 2)
    res['body_turn_deg'] = round(float(max(np.degrees((r0 * Rot.from_quat(x)).magnitude()) for x in P[:, 3:])), 3); C['6 body turn < 0.5 deg, shift < 3 mm'] = res['body_turn_deg'] < TURN_DEG and res['body_shift_mm'] < SHIFT_MM
    v = by_axis(P[:, 3:]); waist = [int(m.joint('waist_%s_joint' % n).qposadr[0]) for n in ('yaw', 'roll', 'pitch')]; w = 1e3 * (Q[rows][:, waist] - Q[rows[0], waist])
    res['body_turn_by_axis'] = dict(axes=['roll', 'pitch', 'vertical'], end_deg=np.round(v[-1], 3).tolist(), end_total_deg=round(float(np.linalg.norm(v[-1])), 3), largest_deg=np.round(np.abs(v).max(axis=0), 3).tolist(),
                                    waist=['yaw', 'roll', 'pitch'], waist_end_mrad=np.round(w[-1], 2).tolist(), waist_largest_mrad=np.round(np.abs(w).max(axis=0), 2).tolist())      # reported, no criterion
    res['true_in_leg_mm'] = {s: {k: round(float(min(x for x, n in zip(R[k], part_of) if n == s)), 2) for k in ('part_rack', 'hand_rack')} for s in ('leg1', 'leg2') if s in part_of}
    end = max([x['t0'] + x['t'][-1] for x in live['played'] if x['seg'] == 'leg2' and x['t']], default=np.inf); still = bool(t[-1] - end >= STILL_S - np.median(np.diff(T)) - 1e-6)      # standstill since the last row of leg 2; the record has one row per 0.04 s
    front = np.array(R['front']); res['front_depth_end_mm'] = round(1e3 * float(front[-1]), 1); last = t >= t[-1] - STILL_S - 1e-6
    res['ordered_slot'] = slot; res['place_mm'] = {k: round(min(x[k] for x, n in zip(R['inside'], last) if n), 1) for k in walls}      # smallest distance of the part to each wall of the ordered slot during the last second; negative = on the other side
    C['7 full depth in the ordered slot %s reached and held for %.1f s' % (slot, STILL_S)] = min(res['place_mm'].values()) > 0 and live['state'] == 'done' and bool(np.all(front[last] >= FULL - FULL_TOL)) and still
    law = live.get('takeover_law'); done, law_done = timetable(live['jobs'], live.get('rest_fits', []), law) if all(j.get('t_start') is not None and np.isfinite(j['wall_s'] or 0.) for j in live['jobs']) and np.isfinite([x for f in live.get('rest_fits', []) for x in f] + list(law or [])).all() else ([None] * len(live['jobs']), np.inf); res['done_s'] = {j['name']: None if d is None else round(d, 3) for j, d in zip(live['jobs'], done)}      # one processor does all of them
    res['late'] = [j['name'] for j, d in zip(live['jobs'], done) if j['late'] or d is None or not d <= j['slot_s']] + (['leg law of the take-over'] if live['takeover_late'] or law is None or not law_done <= law[1] else []) + ([] if live.get('rest_fits') else ['head pictures: no computing times']); res['waiting_times_s'] = live['waits']; res['fingers'] = live['fingers']; C['8 no late computing time, exact mode'] = not res['late'] and live['late'] == 'refuse'
    old = load('inhand_dock.json')['in_hand'] if os.path.isfile(os.path.join(run, 'inhand_dock.json')) else dict(ok=None, reason='no record')
    res['older_estimate'] = old['reason']; C['9 older estimate not computed (its time is not judged)'] = old['ok'] is False and str(old['reason']).startswith('not computed')
    dock = next((j for j in live['jobs'] if j['name'] == JOBS[0]), None); res['first_calculation_s'] = None if dock is None else dock.get('t_start'); begin = {x['seg']: x['t0'] for x in live['played'] if x['t']}; res['range_in_stage1'] = None
    if live.get('first_estimate') is not None and dock is not None and dock.get('t_start') is not None and 'stage1' in begin:      # from the picture to the start of leg 1; from then on the later picture counts
        def held(q):
            d.qpos[:] = q; mj.mj_kinematics(m, d); A = np.eye(4); X = d.xmat[wid].reshape(3, 3); A[:3, :3] = X.T @ d.xmat[pid].reshape(3, 3); A[:3, 3] = X.T @ (d.xpos[pid] - d.xpos[wid]); return A
        since = float(late_one.get('t_picture', dock['t_start']))
        k0 = int(np.abs(T - since).argmin()); W0 = [held(Q[i]) for i in range(k0, len(T)) if T[i] <= begin.get('leg1', np.inf)]; n = max(int(np.searchsorted(T[k0:], begin['stage1'])), 1)
        turn = live['turn'] if 'turn' in live else TURN_UP_TO_F1; value, checked = checked_range(np.array(live['first_estimate'], float), W0[0], W0, hull, turn); at_start = checked_range(np.array(live['first_estimate'], float), W0[0], W0[:n], hull, turn)[0]
        rows = live['row_check'] if isinstance(live['row_check'], dict) else {}; left = [rows.get(g, -np.inf) - RULE_MM[g] for g in ('part_wall', 'part_shelf', 'part_other_rack')]      # what the row check of this run leaves
        E = np.array(live['first_estimate'], float) - W0[0]; wrong = 1e3 * np.linalg.norm(hull @ E[:3, :3].T + E[:3, 3], axis=1).max()      # farthest point of the part, estimate against the true pose at that picture
        res['range_in_stage1'] = dict(error_of_the_estimate_mm=round(float(wrong), 2), value={k: round(v, 2) for k, v in value.items()}, before_stage1={k: round(v, 2) for k, v in at_start.items()}, limit=dict(RANGE, farthest_point_mm=round(float(min(RANGE['farthest_point_mm'], *left)), 2)), turn_checked_deg=checked, age_at_the_start_s=round(begin['stage1'] - since, 2), picture='late' if late_one else 'first')
    x = res['range_in_stage1']; C['10 part inside the range that was checked for stage 1'] = x is not None and x['turn_checked_deg'] >= RANGE['turn_deg'] and all(x['value'][k] <= v for k, v in x['limit'].items())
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
    res['phases'] = [e[:2] for e in live['events']]; res['computing_times_s'] = {j['name']: [j['wall_s'], j['slot_s']] for j in live['jobs']}; res['row_check'] = live['row_check']
    have = [j for j in live['jobs'] if 'load' in j]; res['computer'] = dict(largest_load=max([j['load'] for j in have], default=None), least_free_gb=min([j['free_gb'] for j in have], default=None), numpy_huge_pages=live.get('numpy_huge_pages'), nice=live.get('nice')); res['stage1_start'] = live.get('stage1_start')
    res['planned_margins_mm'] = {x['seg']: x.get('margins_mm') for x in live['played']}; res['rest_at_stop'] = live['rest_at_stop']; res['end'] = audit['stop']; res['start_conditions'] = live.get('start_conditions'); res['before_row_0'] = live.get('moved_before_row_0', []); res['waist_added'] = dict(setting=live.get('waist_law', 'off'), **(live.get('waist_added') or {}))
    res['criteria'] = C; res['all'] = all(C.values()); res['control_tick'] = CONTROL_TICK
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
    res = judge(os.path.abspath(argv[1]), argv[4] if len(argv) > 4 else None); res['walk'] = None      # argv[4]: text of the registration
    if len(argv) > 3 and res['first_calculation_s'] is not None: res['walk'] = same_walk(argv[1], argv[3], res['first_calculation_s'])      # argv[3]: folder of the run whose stand stage 1 was planned for
    with open(argv[2], 'x') as f:
        json.dump(res, f, indent=1, default=float)
    if res.get('invalid'): print('INVALID RUN: ' + ('' if res['invalid'].startswith('late picture: ') else 'the settings are not those of the registration: ') + res['invalid'])
    for k, v in res['criteria'].items():
        print('%-95s %s' % (k, 'PASS' if v else 'NOT PASSED' + (': ' + OUTSIDE if k.startswith('10 ') and res['range_in_stage1'] else '')))
    for x in res['pictures']:
        print('picture at %.3f s (leg %d): error of the estimate %.2f mm; drift of the part after it: %s; sideways or down alone against the same budget: %+.2f mm' % (
            x['t_picture'], x['leg'], x['error_of_the_estimate_mm'], x['worst_point_then'], x['sideways_or_down_above_budget_mm']))
        print('     sideways or down from the ESTIMATED pose, against the allowance of the planner (a + b x time): %+.2f mm%s' % (x['planner_allowance_exceeded_mm'], '' if x['planner_allowance_exceeded_mm'] <= 0 else '   ALLOWANCE EXCEEDED'))
    x = res['body_turn_by_axis']; print('body turn since the take-over by axis (reported, no limit): at the end total %.3f deg, roll %+.3f, pitch %+.3f, about the vertical %+.3f; largest %.3f / %.3f / %.3f' % (x['end_total_deg'], *x['end_deg'], *x['largest_deg']))
    print('waist since the take-over (reported): at the end roll %+.2f mrad, pitch %+.2f mrad, yaw (commanded) %+.1f mrad; largest roll %.2f, pitch %.2f' % (*x['waist_end_mrad'][1:], x['waist_end_mrad'][0], *x['waist_largest_mrad'][1:]))
    for s, x in res['true_in_leg_mm'].items():
        y = res['planned_margins_mm'].get(s); believed = 'NOT RECORDED' if not y else 'part to shelf / divider / opposite wall %s, hand %s mm' % tuple(' / '.join('-' if y.get(k) is None else '%.2f' % y[k] for k in ks) for ks in (('part_z-', 'part_y-', 'part_y+'), ('hand',)))
        print('distances in %s: %s %s; true, to both racks and all other parts: part %.2f, hand %.2f mm (80 = that or more). Not the same definition: believed over the planned rows to these sides, true over all rows of the record from the start of this leg to the start of the next one or the end' % (s, 'the program calculated with the smaller distance of planner and picture for each side (the planner alone: record of the rack check)' if res.get('rack_refuses') else 'the program believed', believed, x['part_rack'], x['hand_rack']))
    for k, x in (res['start_conditions'] or {}).items(): print('condition of the registration, %-24s %s: %s' % (k, 'MET' if x['ok'] else 'NOT MET', ', '.join('%s %s' % (a, b) for a, b in x.items() if a != 'ok')))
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
    print('ordered slot %s, smallest distance of the part to its walls during the last second (mm, negative = on the other side): %s' % (res['ordered_slot'], res['place_mm']))
    if res['missing_in_the_record']: print('MISSING IN THE RECORD: ' + ', '.join(res['missing_in_the_record']))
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
    print('largest step between two rows of the record since the take-over: %.4f s (limit %.4f)' % (res['largest_step_of_the_record_s'], ROW_GAP_S))
    for rule, text in zip(OWN_SURFACE_MM, ('forearm, wrist, hand, upper arm and held part', 'held part', 'the two wrist pairs')):
        print('own links, collision shapes and visible meshes, %s (limit %.0f mm): %s' % (text, OWN_SURFACE_MM[rule], '; '.join('%s %s' % (s, 'more than 60 mm' if x['pair'][0] is None else '%.2f mm at %.2f s, %s / %s (%s)' % (x['least_mm'], x['t'], *x['pair'], x['kind'])) for s, x in res[rule].items())))
    print('NOT evaluated here: load of each foot and reserve of the soles (not in the record of the engine); distances only at 25 rows per second')
    print('ALL', res['all'], '' if res['criteria']['10 part inside the range that was checked for stage 1'] or not res['range_in_stage1'] else '  NOT PASSED: ' + OUTSIDE)
    return 0 if res['all'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
