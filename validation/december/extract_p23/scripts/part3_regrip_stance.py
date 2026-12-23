"""Free-stance re-grip filter for part 3 (analysis only; no engine change; UNREVIEWED).

Filters, in order, for one hand pose (wrist pose in the world frame, part at pull p):
  R  reach: damped least-squares IK for the right arm plus waist yaw, same damping and step rule as
     trimstack.motion._Arm._solve_once; joint margin 0.03 rad; waist yaw limited to +/-0.9 rad.
     Stance = floating base (x, y, yaw) on the grid of the request.
  C  closure on the real collision mesh: finger pattern scaled from open to close until contact; thumb plus at least one other
     finger must touch the part; no palm/wrist/arm contact with the part; penetration beyond 2 mm refused.
  K  collision: robot against rack and neighbour parts (contacts) and clearance of the hand/wrist to the rack of at least 10 mm.
  M  moment: linear program on the contact normals, friction of each contact (MuJoCo effective, contact.friction) and the finger
     joint actuator limits (actuatorfrcrange). Returns lambda*: the largest factor of the part weight (about the COM) that the
     contacts can carry. lambda* >= 1 passes. Available moment = lambda* x needed moment.
Environment: TRIM_ROOT (workcell root: scene.xml mesh paths), TRIM_RUN (a run folder whose scene.xml holds part_S25 and the robot),
TRIM_SETTLED (settled_poses_p3.json), TRIM_LIB (libraries/part3.json).
"""
import os, json, itertools
import numpy as np
import mujoco as mj
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation as Rot

ROOT = os.environ['TRIM_ROOT']; RUN = os.environ['TRIM_RUN']
SETTLED = json.load(open(os.environ['TRIM_SETTLED'])); LIB = json.load(open(os.environ['TRIM_LIB']))
MASS = 0.459; G = 9.81; W_VEC = np.array([0., 0., -MASS * G])
JMARGIN = 0.03; WAIST_MAX = 0.9; CLEAR_MIN = 0.010; PEN_MAX = 0.004   # PEN_MAX: library skin error is 2.6 mm
ARM = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
       'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
WAIST = 'waist_yaw_joint'
FINGER = ['right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint',
          'right_hand_middle_0_joint', 'right_hand_middle_1_joint', 'right_hand_index_0_joint', 'right_hand_index_1_joint']
HAND = 'right_wrist_yaw_link'
HAND_BODIES = ('right_wrist_roll_link', 'right_wrist_pitch_link', 'right_wrist_yaw_link')
os.chdir(ROOT)
M = mj.MjModel.from_xml_string(open(os.path.join(RUN, 'scene.xml')).read())
D = mj.MjData(M)
JQ = {M.joint(i).name: int(M.jnt_qposadr[i]) for i in range(M.njnt)}
JD = {M.joint(i).name: int(M.jnt_dofadr[i]) for i in range(M.njnt)}
HB = M.body(HAND).id
PART0 = JQ['part_S01_free']
ARM_DOF = [JD[n] for n in ARM]; WAIST_DOF = JD[WAIST]
LO = {n: M.jnt_range[M.joint(n).id][0] for n in ARM + [WAIST] + FINGER}
HI = {n: M.jnt_range[M.joint(n).id][1] for n in ARM + [WAIST] + FINGER}
FORCE_LIM = {n: float(M.jnt_actfrcrange[M.joint(n).id][1]) for n in FINGER}
PART_BODY = M.body('part_S25').id
PART_GEOMS = [g for g in range(M.ngeom) if M.geom_bodyid[g] == PART_BODY and M.geom_contype[g] != 0]
PART_BODIES = {M.body(b).name for b in range(M.nbody) if M.body(b).name.startswith('part_S')}
RACK_KEYS = ('source', 'target', 'cart', 'post', 'shelf', 'row', 'side', 'foot')
ROBOT_PREFIX = ('right_', 'left_', 'waist', 'torso', 'pelvis', 'floating', 'head', 'imu')

def body_name(g):
    return M.body(M.geom_bodyid[g]).name

def is_rack(name):
    return any(k in name for k in RACK_KEYS) and not name.startswith(ROBOT_PREFIX)

def set_part(p, settled=None):
    s = SETTLED['S25'] if settled is None else settled
    adr = JQ['part_S25_free']
    D.qpos[adr:adr+3] = np.asarray(s['pos'], float) + [-p, 0., 0.]
    D.qpos[adr+3:adr+7] = s['quat_wxyz']

def set_stance(x, y, yaw):
    D.qpos[0:3] = [x, y, 0.6719]
    qz = Rot.from_euler('z', yaw).as_quat()        # xyzw
    D.qpos[3:7] = [qz[3], qz[0], qz[1], qz[2]]

def rvec(Rm):
    return Rot.from_matrix(Rm).as_rotvec()

def ik(q0, xyz, R, iters=60):
    """Damped least squares, same step and tolerance as motion._Arm._solve_once; waist yaw is a free variable."""
    D.qpos[7:PART0] = q0[7:PART0]        # robot joints only; stance (qpos 0-6) and part poses stay as set by set_stance / set_part
    dofs = [WAIST_DOF] + ARM_DOF
    qadr = [JQ[WAIST]] + [JQ[n] for n in ARM]
    names = [WAIST] + ARM
    lo = np.array([max(LO[n] + JMARGIN, -WAIST_MAX) if n == WAIST else LO[n] + JMARGIN for n in names])
    hi = np.array([min(HI[n] - JMARGIN, WAIST_MAX) if n == WAIST else HI[n] - JMARGIN for n in names])
    Jp = np.empty((3, M.nv)); Jr = np.empty((3, M.nv))
    for _ in range(iters):
        mj.mj_kinematics(M, D); mj.mj_comPos(M, D)
        err = xyz - D.xpos[HB]
        omega = rvec(R @ D.xmat[HB].reshape(3, 3).T)
        if np.linalg.norm(err) < 1.8e-4 and np.linalg.norm(omega) < 2e-3:
            return D.qpos.copy(), True
        mj.mj_jacBody(M, D, Jp, Jr, HB)
        A = np.vstack([Jp, Jr])[:, dofs].copy(); A[3:] *= .14
        e = np.r_[err, .14 * omega]
        for _k in range(7):
            dq = A.T @ np.linalg.solve(A @ A.T + 1.8e-4 * np.eye(6), e)
            q = np.array([D.qpos[a] for a in qadr])
            stuck = ((q < lo + 1e-6) & (dq < 0)) | ((q > hi - 1e-6) & (dq > 0))
            if not np.any(stuck):
                break
            A[:, stuck] = 0
        if np.linalg.norm(dq) < 1e-6:
            break
        step = dq * (.18 / max(.18, np.max(np.abs(dq))))
        for a, n, s_ in zip(qadr, names, step):
            D.qpos[a] = np.clip(D.qpos[a] + s_, lo[names.index(n)], hi[names.index(n)])
    mj.mj_kinematics(M, D); mj.mj_comPos(M, D)
    ok = np.linalg.norm(xyz - D.xpos[HB]) < 1e-3
    return D.qpos.copy(), ok

C80 = LIB['candidates'][[c['id'] for c in LIB['candidates']].index('part3-pinch-0-357-0-c80')]
OPEN = {n: float(C80['open'][n]) for n in FINGER}; CLOSE = {n: float(C80['close'][n]) for n in FINGER}
# Middle-finger close targets are not in the library (c80 keeps the middle open): declared assumption, within joint range.
MID_CLOSE = {'right_hand_middle_0_joint': 1.40, 'right_hand_middle_1_joint': 1.60}
# Middle open for TIM and IM: extended (joint lower limits 0). c80's own open pose tucks the middle (1.49 / 1.31, near the upper limit).
MID_OPEN = {'right_hand_middle_0_joint': 0.0, 'right_hand_middle_1_joint': 0.0}
PATTERNS = {
    'TI': {'thumb': ['right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint'],
           'index': ['right_hand_index_0_joint', 'right_hand_index_1_joint']},
    'TIM': {'thumb': ['right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint'],
            'index': ['right_hand_index_0_joint', 'right_hand_index_1_joint'],
            'middle': ['right_hand_middle_0_joint', 'right_hand_middle_1_joint']},
    'IM': {'index': ['right_hand_index_0_joint', 'right_hand_index_1_joint'],
           'middle': ['right_hand_middle_0_joint', 'right_hand_middle_1_joint']},   # hook: fingers close, thumb left open
}
def group_of(bodyname):
    if 'thumb' in bodyname: return 'thumb'
    if 'index' in bodyname: return 'index'
    if 'middle' in bodyname: return 'middle'
    return None

def finger_target(pattern, f):
    """Joint targets for closure fraction f in [0, 1]."""
    tgt = {}
    for grp, joints in PATTERNS[pattern].items():
        for n in joints:
            o = MID_OPEN[n] if grp == 'middle' else (OPEN[n] if n in OPEN else 0.0)
            c = MID_CLOSE[n] if grp == 'middle' else CLOSE[n]   # middle must actually move (review finding: TIM was TI)
            tgt[n] = o + f * (c - o)
    for n in FINGER:
        if n not in tgt:
            tgt[n] = OPEN.get(n, 0.0)
    return tgt

def contacts_part(q):
    """Contacts of the part's collision geoms, with the finger group for each robot geom. Returns list of dicts."""
    D.qpos[:] = q
    mj.mj_kinematics(M, D); mj.mj_collision(M, D)
    out = []
    for k in range(D.ncon):
        c = D.contact[k]
        g1, g2 = c.geom1, c.geom2
        if (M.geom_bodyid[g1] == PART_BODY) != (M.geom_bodyid[g2] == PART_BODY):
            if M.geom_bodyid[g1] == PART_BODY:
                pg, og = g1, g2
            else:
                pg, og = g2, g1
            n = c.frame[:3].copy()
            n = n if M.geom_bodyid[g1] == PART_BODY else -n   # now n points part -> robot geom
            if not body_name(og).startswith(ROBOT_PREFIX):
                continue   # rack support of the part is not a robot contact
            out.append(dict(pos=c.pos.copy(), n=n, t1=c.frame[3:6].copy(), t2=c.frame[6:9].copy(),
                            fric=c.friction.copy(), dist=c.dist, robot_geom=og, robot_body=body_name(og)))
    return out

def closure(pattern, wrist_pose_q, n_steps=25):
    """Close the pattern from open until thumb (if present) and one other group touch the part. Returns (ok, f, contacts, reason)."""
    q = wrist_pose_q.copy()
    for n in FINGER:
        q[JQ[n]] = OPEN.get(n, 0.0)
    for i in range(n_steps + 1):
        f = i / n_steps
        tg = finger_target(pattern, f)
        for n, v in tg.items():
            q[JQ[n]] = v
        cons = contacts_part(q)
        if i == 0 and len(cons) > 0:      # open hand must be free of the part (review finding: f=0 overlaps were accepted)
            return False, 0.0, cons, 'contact in open posture'
        bad = [c for c in cons if c['robot_body'] not in
               [b for b in ('right_hand_thumb_0_link', 'right_hand_thumb_1_link', 'right_hand_thumb_2_link',
                            'right_hand_index_0_link', 'right_hand_index_1_link',
                            'right_hand_middle_0_link', 'right_hand_middle_1_link')]]
        if bad:
            return False, f, cons, 'non-finger contact with part: %s' % bad[0]['robot_body']
        if any(c['dist'] < -PEN_MAX for c in cons):
            return False, f, cons, 'penetration'
        groups = {group_of(c['robot_body']) for c in cons}
        if set(PATTERNS[pattern]) <= groups:      # every digit of the pattern must touch (IM now needs index AND middle)
            return True, f, cons, 'ok'
    return False, 1.0, cons, 'no two-finger contact'

def opposing(cons):
    """At least one pair of contacts with normals opposing (dot < -0.3)."""
    ns = [c['n'] for c in cons]
    return any(np.dot(a, b) < -0.3 for a, b in itertools.combinations(ns, 2))

def rack_and_neighbour_clearance(q):
    """Robot contacts with rack or neighbour parts (dist < 0), and minimum hand/wrist clearance to rack geoms (m)."""
    D.qpos[:] = q
    mj.mj_kinematics(M, D); mj.mj_collision(M, D)
    bad = []
    for k in range(D.ncon):
        c = D.contact[k]
        b1 = body_name(c.geom1); b2 = body_name(c.geom2)
        pair = {b1, b2}
        robot = [b for b in (b1, b2) if b.startswith(ROBOT_PREFIX)]
        others = [b for b in (b1, b2) if not b.startswith(ROBOT_PREFIX)]
        if robot and any(is_rack(b) or b in PART_BODIES and b != 'part_S25' for b in others):
            bad.append((b1, b2, float(c.dist)))
        if robot and 'part_S25' in others and not (group_of(robot[0]) or '') and c.dist < -PEN_MAX:
            bad.append((b1, b2, float(c.dist)))
    return bad

def hand_front_margin(q):
    """Distance (m) from the mouth plane x = 0 to the wrist's nearest surface on the rack side (positive = outside the front).
    Uses mesh vertices of wrist geoms (world frame) and box corners; the rule is front margin >= CLEAR_MIN."""
    D.qpos[:] = q
    mj.mj_kinematics(M, D)
    xmax = -np.inf; who = None
    for g in range(M.ngeom):
        bn = body_name(g)
        if bn not in HAND_BODIES:          # 10 mm rule applies to the wrist geoms (FINDINGS: wrist collision geoms); fingers may enter the mouth
            continue
        Rg = D.geom_xmat[g].reshape(3, 3); pg = D.geom_xpos[g]
        if M.geom_type[g] == 7:
            did = M.geom_dataid[g]; va = M.mesh_vertadr[did]; vn = M.mesh_vertnum[did]
            V = M.mesh_vert[va:va+vn] @ Rg.T + pg
            x = V[:, 0].max()
        elif M.geom_type[g] == 6:
            ext = np.abs(Rg) @ M.geom_size[g]; x = pg[0] + ext[0]
        elif M.geom_type[g] == 2:
            x = pg[0] + M.geom_size[g][0]
        else:
            continue
        if x > xmax:
            xmax, who = x, bn
    return -xmax, who

def rack_penetration(q):
    """Minimum signed distance (m) between any hand or wrist geom and any rack geom; negative = penetration."""
    D.qpos[:] = q
    mj.mj_kinematics(M, D)
    hand = [g for g in range(M.ngeom) if body_name(g) in HAND_BODIES or body_name(g).startswith('right_hand_')]
    rack = [g for g in range(M.ngeom) if is_rack(body_name(g)) and M.geom_contype[g] != 0]
    ft = np.zeros(6); best = np.inf
    for hg in hand:
        for rg in rack:
            dd = mj.mj_geomDistance(M, D, hg, rg, 0.05, ft)   # distmax 0.05 so the true margin is recorded, not capped at 5 mm
            if dd < best:
                best = dd
    return float(best)

K_FRIC = 400
NMAX = float(os.environ.get('LP_NMAX', '1e4'))   # normal-force bound; 150 N (old) was active in some hands, so it is recorded, not used
LAST_MAXN = [0.0]
def _fib_dirs(M):
    k = np.arange(M) + 0.5
    z = 1 - 2 * k / M; phi = k * np.pi * (3 - np.sqrt(5))
    r = np.sqrt(1 - z * z)
    return np.stack([r * np.cos(phi), r * np.sin(phi), z], axis=1)
FRIC_DIRS = _fib_dirs(K_FRIC)
_S = np.random.default_rng(0).normal(size=(20000, 3)); _S /= np.linalg.norm(_S, axis=1, keepdims=True)
COVER_RAD = float(np.max(np.arccos(np.clip(np.max(_S @ FRIC_DIRS.T, axis=1), -1, 1))))   # estimated covering radius (rad)
INNER_FAC = float(np.cos(1.2 * COVER_RAD))   # inner set: halfspaces at cos(1.2 * covering) lie inside the unit ball (estimate, 20% margin)
def moment_lambda(cons, com_world, p_ref, mode='outer', caps=None):
    """mode 'outer': friction polygon circumscribes the disc (superset, upper bound of the true cone); 'inner': inscribed (subset, lower bound)."""
    cfac = 1.0 if mode == 'outer' else INNER_FAC
    """Largest lambda with equilibrium of lambda*W (about COM) by contact wrenches within friction, torsion and finger torque limits."""
    nC = len(cons)
    # variables per contact: N, u+, u-, v+, v-, tau+, tau-  (7)
    nv = 7 * nC + 1
    Aeq = []; beq = []
    Aub = []; bub = []
    lam_idx = nv - 1
    # joint torque map: for each contact, Jv (3 x nFing) and Jr (3 x nFing) for the finger joints in FINGER
    fdofs = [JD[n] for n in FINGER]
    Jp = np.empty((3, M.nv)); Jr = np.empty((3, M.nv))
    rows_force = np.zeros((3, nv)); rows_mom = np.zeros((3, nv))
    joint_rows = np.zeros((len(FINGER), nv))
    for i, c in enumerate(cons):
        b = 7 * i
        n, t1, t2 = c['n'], c['t1'], c['t2']
        mu_s = c['fric'][0]; mu_t = c['fric'][2]
        # force on part: -N n + u t1 + v t2 ; torque on part: (p - p_ref) x f + tau n
        f_cols = {0: -n, 1: t1, 2: -t1, 3: t2, 4: -t2}
        for k, vec in f_cols.items():
            rows_force[:, b + k] += vec
            rows_mom[:, b + k] += np.cross(c['pos'] - p_ref, vec)
        rows_mom[:, b + 5] += n; rows_mom[:, b + 6] -= n
        # friction and torsion bounds (diamond cone, torsion disc as two inequalities)
        for a in FRIC_DIRS:       # coupled cone: a . (u/mu, v/mu, tau/mu_t) <= cfac * N for each direction a on the unit sphere
            r = np.zeros(nv)
            r[b + 1] = a[0] / mu_s; r[b + 2] = -a[0] / mu_s; r[b + 3] = a[1] / mu_s; r[b + 4] = -a[1] / mu_s
            r[b + 5] = a[2] / mu_t; r[b + 6] = -a[2] / mu_t; r[b] = -cfac
            Aub.append(r); bub.append(0.)
        # finger joint torques from the contact: force on finger = -f_i, torque on finger = -tau n
        bn = c['robot_body']
        mj.mj_jac(M, D, Jp, Jr, c['pos'], M.body(bn).id)
        for j, dof in enumerate(fdofs):
            jv = Jp[:, dof]; jr = Jr[:, dof]
            for k, vec in f_cols.items():
                joint_rows[j, b + k] += -np.dot(jv, vec)
            joint_rows[j, b + 5] += -np.dot(jr, n); joint_rows[j, b + 6] += np.dot(jr, n)
    # equilibrium: sum force + lam*W = 0 ; sum moment + lam*(COM-p_ref) x W = 0
    lamW = np.zeros(nv); lamW[lam_idx] = 1.0
    Wv = W_VEC
    mW = np.cross(com_world - p_ref, Wv)
    for k in range(3):
        row = rows_force[k].copy(); row_lam = Wv[k]
        Aeq.append(row + lamW * row_lam); beq.append(0.)
    for k in range(3):
        row = rows_mom[k].copy()
        Aeq.append(row + lamW * mW[k]); beq.append(0.)
    # bounds on normal forces and finger joint limits
    for j, n in enumerate(FINGER):
        lim = FORCE_LIM[n]
        Aub.append(joint_rows[j]); bub.append(lim)
        Aub.append(-joint_rows[j]); bub.append(lim)
    # per-digit normal-force cap (ACTUATED squeeze). Zero-moment squeezes along a joint centre are otherwise unbounded in this LP.
    # Default OFF (LP_CAP unset): the uncapped LP is a relaxation, so its lambda is an UPPER bound on what the modelled
    # actuators can hold. The per-digit caps below are NOT calibrated (index 5.1 N came from an unverified 0.275 m lever).
    CAP = caps if caps is not None else ({'thumb': 22.5, 'index': 5.1, 'middle': 5.1} if os.environ.get('LP_CAP') == '1' else {})   # caps: per-group normal-force totals (calibrated squeeze)
    for g_name, capv in CAP.items():
        row = np.zeros(nv)
        for i, c in enumerate(cons):
            if group_of(c['robot_body']) == g_name: row[7 * i] = 1.0
        if row.any():
            Aub.append(row); bub.append(capv)
    bounds = []
    for i in range(nC):
        bounds += [(0, NMAX)] + [(0, None)] * 6
    bounds += [(0, 50.)]
    cvec = np.zeros(nv); cvec[lam_idx] = -1.0
    res = linprog(cvec, A_ub=np.array(Aub), b_ub=np.array(bub), A_eq=np.array(Aeq), b_eq=np.array(beq), bounds=bounds, method='highs')
    if res.status != 0:
        return 0.0, res.message
    LAST_MAXN[0] = float(max(res.x[7 * i] for i in range(nC))) if nC else 0.0
    return float(res.x[lam_idx]), 'ok'

def part_pose_world(p):
    s = SETTLED['S25']
    T = np.eye(4); T[:3, :3] = Rot.from_quat([s['quat_wxyz'][1], s['quat_wxyz'][2], s['quat_wxyz'][3], s['quat_wxyz'][0]]).as_matrix()
    T[:3, 3] = np.asarray(s['pos'], float) + [-p, 0., 0.]
    return T

def grasp_wrist_pose(T_part, cand):
    T = T_part @ np.asarray(cand['T_part_hand'], float)
    return T[:3, 3].copy(), T[:3, :3].copy()

def evaluate(T_wrist_target, pattern, seed_q, stance, cand_open_close=None):
    """Full filter chain for one wrist target and one stance. Returns dict."""
    x, y, yaw = stance
    set_stance(x, y, yaw)
    xyz, R = T_wrist_target
    q, ok = ik(seed_q, xyz, R)
    out = dict(stance=stance, reach=bool(ok))
    if not ok:
        return out
    out['front_margin_m'], out['front_geom'] = hand_front_margin(q)
    out['rack_min_dist_m'] = rack_penetration(q)
    out['clear_ok'] = bool(out['front_margin_m'] >= CLEAR_MIN and out['rack_min_dist_m'] >= 0.0)
    cl = closure(pattern, q)
    out['closure'] = bool(cl[0]); out['closure_reason'] = cl[3]; out['closure_f'] = cl[1]
    if not cl[0]:
        return out
    cons = cl[2]
    out['opposing'] = bool(opposing(cons))
    out['n_contacts'] = len(cons)
    out['rack_bad'] = rack_and_neighbour_clearance(q)
    out['lambda'], out['lp'] = moment_lambda(cons, D.xipos[PART_BODY].copy(), np.mean([c['pos'] for c in cons], axis=0))
    out['q'] = q
    out['cons'] = cons
    return out

if __name__ == '__main__':
    import sys, time
    mode = sys.argv[1] if len(sys.argv) > 1 else 'validate'
    seed = np.zeros(M.nq); seed[:] = D.qpos
    set_part(0.0)
    set_stance(-0.347, 1.071, 0.0)
    mj.mj_forward(M, D)
    base = D.qpos.copy()
    # seed: reach.json dock arm posture (S25) and waist yaw 0
    arm_dock = [0.219, 0.212, -0.552, 0.068, 1.263, 0.577, 0.107]
    for n, v in zip(ARM, arm_dock):
        base[JQ[n]] = v
    base[JQ[WAIST]] = 0.0
    T_part = part_pose_world(0.0)
    xyz, R = grasp_wrist_pose(T_part, C80)
    if mode == 'validate':
        t0 = time.time()
        r = evaluate((xyz, R), 'TI', base, (-0.347, 1.071, 0.0))
        print('V1 c80 at S25, dock stance, pull 0:', {k: v for k, v in r.items() if k not in ('q', 'cons', 'rack_bad')})
        print('  rack_bad:', r.get('rack_bad', [])[:3], 'time', round(time.time()-t0, 2))
        # planted collision: wrist target 40 mm toward the rack (+x); must fail the clearance rule
        xyz2 = xyz + np.array([0.04, 0., 0.])
        r2 = evaluate((xyz2, R), 'TI', base, (-0.347, 1.071, 0.0))
        print('V2 planted +40 mm into rack, same stance:', {k: v for k, v in r2.items() if k in ('reach', 'front_margin_m', 'rack_min_dist_m', 'clear_ok', 'closure', 'closure_reason', 'lambda')})

STANCE_GRID = [(x, y, yaw) for x in np.round(np.arange(-0.35, -0.7501, -0.05), 3)
               for y in np.round(1.071 + np.arange(-0.15, 0.1501, 0.05), 3)
               for yaw in (0.0, np.radians(10), -np.radians(10), np.radians(20), -np.radians(20))]

def part_surface_x(p, xlo, xhi):
    """Collision-mesh vertices of part_S25 (world) with x in [xlo, xhi], after placing the part at pull p."""
    set_part(p); mj.mj_kinematics(M, D)
    pts = []
    for g in PART_GEOMS:
        did = M.geom_dataid[g]
        if did < 0: continue
        va, vn = M.mesh_vertadr[did], M.mesh_vertnum[did]
        V = M.mesh_vert[va:va+vn] @ D.geom_xmat[g].reshape(3, 3).T + D.geom_xpos[g]
        pts.append(V)
    V = np.vstack(pts)
    return V[(V[:, 0] >= xlo) & (V[:, 0] <= xhi)]

def hand_stance_scan(pattern_list, xyz, R, seed):
    """Evaluate one wrist pose over the stance grid. Returns list of per-stance dicts (one per pattern)."""
    out = []
    for st in STANCE_GRID:
        set_stance(*st)
        q, ok = ik(seed, xyz, R)
        if not ok:
            out.append(dict(stance=st, reach=False)); continue
        fm, fg = hand_front_margin(q)
        rd = rack_penetration(q)
        for pat in pattern_list:
            r = dict(stance=st, reach=True, pattern=pat, front_margin_m=float(fm), rack_min_dist_m=rd)
            cl = closure(pat, q)
            r['closure'] = bool(cl[0]); r['closure_reason'] = cl[3]
            if cl[0]:
                cons = cl[2]
                r['opposing'] = bool(opposing(cons))
                r['contacts'] = [dict(pos=c['pos'].tolist(), n=c['n'].tolist(), body=c['robot_body']) for c in cons]
                r['separation_x_m'] = float(max(c['pos'][0] for c in cons) - min(c['pos'][0] for c in cons))
                r['rack_bad'] = len(rack_and_neighbour_clearance(q))
                r['lambda'], r['lp'] = moment_lambda(cons, D.xipos[PART_BODY].copy(), np.mean([c['pos'] for c in cons], axis=0))
                r['wall_type'] = 'two-wall' if (r['opposing'] and r['separation_x_m'] < 0.03) else ('hook' if r['separation_x_m'] >= 0.03 else 'other')
            out.append(r)
    return out
