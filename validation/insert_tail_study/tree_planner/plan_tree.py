"""Two-tree sampling planner (RRT-Connect style) for the stance B insertion study. Offline; geometry only.

State q8 = 7 right-arm joints + waist yaw. Base pelvis fixed (argument). Waist roll and pitch fixed (argument, pitch -0.08).
Left arm and legs taken from a fixed background posture (knot 14 of the reference chain).

Environment (no paths are written in this file):
  STANCE_TMP  directory with yaw9.py, stance_core.py, screen.py, arc_out/, bwin/
  TOL_TMP     directory with tol_core.py and dist5.py
  HOLD2_TMP   directory with reach39bv.py
  REPO_DIR    worktree containing trimstack/ (insert_plan.py)
  WORK_DIR    scratch directory for the private checker model and logs (never the repository)
  TRIM_ROOT, TRIM_MODELS, TRIM_CANDIDATE_LIB, TRIM_HOLD_RUN, MUJOCO_GL as used by the stance helpers.

Modes: validate (fast vs slow check), test (planted and stance A tests), run (one base and seed).
"""
import os, sys, time, json, math, argparse
from collections import Counter
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot


def _env(k):
    v = os.environ.get(k)
    if not v:
        raise SystemExit('missing environment variable ' + k)
    return v


STANCE, WORK = _env('STANCE_TMP'), _env('WORK_DIR')
for _p in (STANCE, _env('TOL_TMP'), _env('REPO_DIR'), _env('HOLD2_TMP')):
    sys.path.insert(0, _p)
sys.argv = ['yaw9.py', 'INH', '/dev/null']
exec(open(os.path.join(STANCE, 'yaw9.py')).read().split('TOT = ')[0])   # pl, KN, TG, PARTP, REL, LO, HI, pelvis, t_of, S, IPL
import tol_core as TC
import dist5

PITCH = -0.08
WY_LO, WY_HI = -0.20, 0.20
SUPPORT_TOKEN = 'shelf'     # rack geoms whose name contains this are the support surfaces of the set-down
ROLL_LO, ROLL_HI = -0.20, -0.06     # waist roll is a planning variable (state index 8)
NDIM = 9
JM = 0.03                 # joint margin (rad) on the 7 arm joints
MOUTH = float(pl.mouth_x)
FRONT_MM = 10.0           # goal: whole part in front of the mouth plane by at least this
BG = np.asarray(KN[14]['qa'], float)   # legs, torso and left arm background
# right-hand fingers, qpos order (thumb0,thumb1,thumb2,middle0,middle1,index0,index1); the actuator order of KN qa
# (thumb, index, middle) is NOT the qpos order, so the grip is set explicitly from the loaded grip
GRIP_QPOS = np.array([-0.1352, -0.5175, -1.0495, 0.2412, 0.1225, 0.1333, 0.2724])


def roll_ramp(k):
    """Reference waist roll at knot k (chainsave waist formula), clipped to the planner range."""
    return float(np.clip(-0.06 - 0.14 * min(t_of[k] / T_RAMP, 1.0), ROLL_LO, ROLL_HI))


def wy_ramp(k):
    """Reference waist yaw at knot k (yaw9 ramp), clipped to the planner range."""
    return float(np.clip(-0.28 + 0.43 * min(t_of[k] / T_RAMP, 1.0), WY_LO, WY_HI))


# ---------------- private checker model (copy of the planner model; contact bits set for the checker only) -------------
MJB = os.path.join(WORK, 'checker_model_%d.mjb' % os.getpid())
# Compile-time broadphase: MuJoCo leaves out geoms that have zero contype and conaffinity when the model is compiled.
# The planner model (pl.m) has zero bits on the part pieces, so it cannot be used for contacts. The helper model TC.M
# has every collision geom with nonzero bits at compile time; the bits are reset below for the checker only.
mj.mj_saveModel(TC.M, MJB)
M2 = mj.MjModel.from_binary_path(MJB)
D2 = mj.MjData(M2)
PART_BODY = M2.body(TC.PART).id
PART_ADR = int(M2.jnt_qposadr[M2.joint(TC.PART + '_free').id])
WRIST_BODY = M2.body('right_wrist_yaw_link').id
INH = np.asarray(S.INH, float)


def _cls(g):
    if not (TC.M.geom_contype[g] or TC.M.geom_conaffinity[g]):
        return 'visual'     # not a collision geom in the original model (TC.COLL); never checked
    b = M2.body(M2.geom_bodyid[g]).name
    if b == 'world':
        return 'floor'
    if b == TC.PART:
        return 'part'
    if b in ('source_cart', 'target_cart'):
        return 'rack'
    if b.startswith('part_S'):
        return 'other'
    if b.startswith('right_hand'):
        return 'hand'
    if b.startswith('right_wrist_yaw'):
        return 'wristyaw'   # fixed to the part: no part rule
    if b.startswith('right_wrist'):
        return 'wrist'
    if b.startswith('right_elbow'):
        return 'elbow'
    if b.startswith('right_shoulder'):
        return 'rsh'
    return 'body'


CLS = [_cls(g) for g in range(M2.ngeom)]
CT = dict(part=1, rack=2, hand=4, wrist=4, wristyaw=4, elbow=4, rsh=4, body=8, floor=16, other=0, visual=0)
CA = dict(part=14, rack=13, hand=11, wrist=11, wristyaw=11, elbow=11, rsh=11, body=7, floor=5, other=0, visual=0)
for g in range(M2.ngeom):
    M2.geom_contype[g] = CT[CLS[g]]
    M2.geom_conaffinity[g] = CA[CLS[g]]
    if CT[CLS[g]] or CA[CLS[g]]:
        M2.geom_margin[g] = 0.006           # contacts reported below 6 mm; thresholds are at most 5 mm
# clearance thresholds (m) by unordered class pair; pairs not listed are not checked (held region, body-body, arm self)
_TH = {('part', 'rack'): 3, ('hand', 'rack'): 3, ('wrist', 'rack'): 3, ('elbow', 'rack'): 3, ('rsh', 'rack'): 3,
       ('wristyaw', 'rack'): 3, ('body', 'rack'): 3, ('body', 'part'): 5, ('part', 'rsh'): 5, ('body', 'elbow'): 5,
       ('body', 'hand'): 5, ('body', 'wrist'): 5, ('body', 'wristyaw'): 5, ('body', 'rsh'): 5,
       # item (e) additions: free wrist links and elbow against the part; arm links against each other and the floor
       ('part', 'wrist'): 5, ('part', 'elbow'): 5, ('hand', 'rsh'): 5, ('wrist', 'rsh'): 5, ('elbow', 'rsh'): 5,
       ('hand', 'elbow'): 5, ('hand', 'wrist'): 5, ('wrist', 'elbow'): 5,
       ('part', 'floor'): 3, ('hand', 'floor'): 3, ('wrist', 'floor'): 3, ('elbow', 'floor'): 3, ('rsh', 'floor'): 3,
       ('wristyaw', 'floor'): 3}
if os.environ.get('TH_ARM_BODY'):          # experiment knob: arm-to-body threshold (mm) for hand/wrist/elbow/rsh/wristyaw vs body
    for _k in list(_TH):
        if 'body' in _k and _k not in (('body', 'rack'), ('body', 'part')):
            _TH[_k] = float(os.environ['TH_ARM_BODY'])
TH = {tuple(sorted(k)): v * 1e-3 for k, v in _TH.items()}
FROMTO = np.zeros(6)
def _steps(b1, b2):
    # kinematic distance between two bodies through their common ancestor
    anc = []
    x = b1
    while x > 0:
        anc.append(x); x = M2.body_parentid[x]
    anc.append(0)
    y, d2 = b2, 0
    while y not in anc:
        y = M2.body_parentid[y]; d2 += 1
    return anc.index(y) + d2

def _steps(b1, b2):
    """Kinematic distance between two bodies through their common ancestor."""
    anc = []
    x = b1
    while True:
        anc.append(x)
        if x == 0:
            break
        x = M2.body_parentid[x]
    y, d2 = b2, 0
    while y not in anc:
        y = M2.body_parentid[y]; d2 += 1
    return anc.index(y) + d2


ARMSET = ('hand', 'wrist', 'wristyaw', 'elbow', 'rsh')
PAIRS = []        # (geoms A, geoms B, threshold m, class A, class B), checked by bounding-sphere prefilter + mj_geomDistance
ARM_ARM = []      # arm-arm pairs whose bodies are more than two kinematic steps apart (adjacent links touch by construction)
FLOOR_PAIRS = []  # (class, threshold m): floor clearance, sphere lower bound (or part vertices)
for (ka, kb), thr in TH.items():
    A = np.array([g for g in range(M2.ngeom) if CLS[g] == ka], int)
    B = np.array([g for g in range(M2.ngeom) if CLS[g] == kb], int)
    if not (len(A) and len(B)):
        continue
    if 'floor' in (ka, kb):
        FLOOR_PAIRS.append(('part' if 'part' in (ka, kb) else [ka, kb][0] if kb == 'floor' else kb, thr))
        continue
    if ka in ARMSET and kb in ARMSET:
        ok = [(int(a), int(b)) for a in A for b in B if a != b and _steps(M2.geom_bodyid[a], M2.geom_bodyid[b]) > 2]
        if ok:
            ARM_ARM.append((np.array([a for a, _ in ok]), np.array([b for _, b in ok]), thr, ka, kb))
        continue
    PAIRS.append((A, B, thr, ka, kb))
# frozen-part pairs (opening/retreat rows, Checker.hand_part_check): part vs the hand-side classes, mm thresholds
FROZEN_THR = {'hand': 3, 'wrist': 5, 'wristyaw': 3, 'elbow': 5, 'rsh': 5}
FROZEN_PAIRS = []
_pA = np.array([g for g in range(M2.ngeom) if CLS[g] == 'part'], int)
for _kx, _thr in FROZEN_THR.items():
    _B = np.array([g for g in range(M2.ngeom) if CLS[g] == _kx], int)
    if len(_B):
        FROZEN_PAIRS.append((_pA, _B, _thr * 1e-3, 'part', _kx))
FLOOR_G = [g for g in range(M2.ngeom) if CLS[g] in ARMSET]
FLOOR_Z = 0.0      # world floor at z = 0 (the world plane geom)
FLOOR_THR = 0.003

PART_GEOMS = [g for g in range(M2.ngeom) if CLS[g] == 'part']
PV = []
for g in PART_GEOMS:
    assert M2.geom_type[g] == int(mj.mjtGeom.mjGEOM_MESH), 'part geom is not a mesh'
    mid = M2.geom_dataid[g]
    va, vn = M2.mesh_vertadr[mid], M2.mesh_vertnum[mid]
    PV.append((g, M2.mesh_vert[va:va + vn].astype(float)))


def part_verts(D):
    return np.vstack([D.geom_xpos[g] + V @ D.geom_xmat[g].reshape(3, 3).T for g, V in PV])


def pelvis_for(x, y, yaw):
    return np.asarray(pelvis(x, y, 0.775, yaw), float)


class Checker:
    """Valid(q8) for one base and one waist roll. barrier=True adds the planted mouth barrier (test only)."""

    def __init__(self, base7, roll, barrier=False):
        self.base = np.asarray(base7, float)
        self.roll = float(roll)
        self.barrier = barrier
        self.release = False     # set-down/release rows (knots 66 to 83): part on its own shelf is support, not a clearance rule
        self.calls = 0
        self.fail = Counter()
        self.first_fail = []

    def q50(self, q8):
        q = np.zeros(50)
        q[:7] = self.base
        q[7:50] = BG; q[43:50] = GRIP_QPOS if getattr(self, 'finger', None) is None else self.finger
        q[19], q[20], q[21] = q8[7], (q8[8] if len(q8) > 8 else self.roll), PITCH
        q[36:43] = q8[:7]
        return q

    def set_state(self, q8):
        D2.qpos[:50] = self.q50(q8)
        mj.mj_kinematics(M2, D2)
        Th = np.eye(4); Th[:3, :3] = D2.xmat[WRIST_BODY].reshape(3, 3); Th[:3, 3] = D2.xpos[WRIST_BODY]
        Tp = Th @ INH
        if getattr(self, 'frozen_pose', None) is not None:   # part released: pose frozen, not taken from the hand
            fp, fq = self.frozen_pose
            D2.qpos[PART_ADR:PART_ADR + 3] = fp
            D2.qpos[PART_ADR + 3:PART_ADR + 7] = fq
        else:
            if getattr(self, 'part_offset', None) is not None:   # planted-collision test only (world-frame shift of the part)
                Tp = Tp.copy(); Tp[:3, 3] = Tp[:3, 3] + self.part_offset
            D2.qpos[PART_ADR:PART_ADR + 3] = Tp[:3, 3]
            D2.qpos[PART_ADR + 3:PART_ADR + 7] = Rot.from_matrix(Tp[:3, :3]).as_quat()[[3, 0, 1, 2]]
        mj.mj_kinematics(M2, D2)

    def part_pose(self, q8):
        self.set_state(q8)
        return D2.xpos[PART_BODY].copy(), D2.xmat[PART_BODY].reshape(3, 3).copy()

    def lead(self, q8):
        """Leading end depth (m) relative to the mouth plane: + inside, - in front."""
        self.set_state(q8)
        return float(part_verts(D2)[:, 0].max() - MOUTH)

    def check(self, q8):
        self.calls += 1
        a = q8[:7]
        if np.any(a < pl.arm.ranges[0] + JM) or np.any(a > pl.arm.ranges[1] - JM):
            j = int(np.argmax(np.maximum(pl.arm.ranges[0] + JM - a, a - pl.arm.ranges[1] + JM)))
            return self._fail(('joint', 'arm%d' % j))
        if q8[7] < WY_LO or q8[7] > WY_HI:
            return self._fail(('joint', 'waist_yaw'))
        if len(q8) > 8 and (q8[8] < ROLL_LO - 1e-12 or q8[8] > ROLL_HI + 1e-12):
            return self._fail(('joint', 'waist_roll'))
        self.set_state(q8)
        # Engine contacts (mj_collision) are NOT used: mesh-mesh pairs such as right_shoulder_roll_link vs torso_link
        # gave no contact at -4 mm penetration (diag7). Each threshold class pair is checked with mj_geomDistance after a
        # bounding-sphere prefilter (centre distance minus radii below 12 mm), so no pair is silently dropped.
        cen, rb = D2.geom_xpos, M2.geom_rbound
        for A, B, thr, ka, kb in PAIRS:
            dc = np.linalg.norm(cen[A][:, None, :] - cen[B][None, :, :], axis=2) - rb[A][:, None] - rb[B][None, :]
            ii, jj = np.nonzero(dc < 0.012)
            for i, j in zip(ii, jj):
                d = mj.mj_geomDistance(M2, D2, int(A[i]), int(B[j]), 0.012, FROMTO)
                thr_eff = thr
                if self.release and ka == 'part' and kb == 'rack' and SUPPORT_TOKEN in (M2.geom(int(B[j])).name or ''):
                    thr_eff = 0.0      # support contact: touching is allowed, penetration is not
                if d < thr_eff:
                    g1, g2 = int(A[i]), int(B[j])
                    names = (M2.body(M2.geom_bodyid[g1]).name, M2.body(M2.geom_bodyid[g2]).name)
                    return self._fail(('contact', '%s|%s' % (ka, kb), '%s|%s' % names, round(float(d) * 1e3, 2)))
        if getattr(self, 'hand_part_check', False):
            for A, B, thr, ka, kb in FROZEN_PAIRS:
                dc = np.linalg.norm(cen[A][:, None, :] - cen[B][None, :, :], axis=2) - rb[A][:, None] - rb[B][None, :]
                for i, j in zip(*np.nonzero(dc < 0.012)):
                    d = mj.mj_geomDistance(M2, D2, int(A[i]), int(B[j]), 0.012, FROMTO)
                    if d < thr:
                        g1, g2 = int(A[i]), int(B[j])
                        names = (M2.body(M2.geom_bodyid[g1]).name, M2.body(M2.geom_bodyid[g2]).name)
                        return self._fail(('contact', '%s|%s' % (ka, kb), '%s|%s' % names, round(float(d) * 1e3, 2)))
        for A, B, thr, ka, kb in ARM_ARM:
            dc = np.linalg.norm(cen[A] - cen[B], axis=1) - rb[A] - rb[B]
            for i in np.nonzero(dc < 0.012)[0]:
                d = mj.mj_geomDistance(M2, D2, int(A[i]), int(B[i]), 0.012, FROMTO)
                if d < thr:
                    g1, g2 = int(A[i]), int(B[i])
                    names = (M2.body(M2.geom_bodyid[g1]).name, M2.body(M2.geom_bodyid[g2]).name)
                    return self._fail(('contact', '%s|%s' % (ka, kb), '%s|%s' % names, round(float(d) * 1e3, 2)))
        # floor: part vertices (exact) and arm geoms (sphere lower bound), world plane at FLOOR_Z
        zmin = part_verts(D2)[:, 2].min() - FLOOR_Z
        if zmin < FLOOR_THR:
            return self._fail(('contact', 'part|floor', 'part_S15|world', round(float(zmin) * 1e3, 2)))
        for g in FLOOR_G:
            zl = cen[g][2] - rb[g] - FLOOR_Z
            if zl < FLOOR_THR:
                return self._fail(('contact', '%s|floor' % CLS[g], M2.body(M2.geom_bodyid[g]).name + '|world', round(float(zl) * 1e3, 2)))
        if self.barrier:
            x = part_verts(D2)[:, 0].max()
            if MOUTH - 0.005 < x < MOUTH + 0.005:
                return self._fail(('barrier',))
        return True, None

    def _fail(self, reason):
        key = reason[0] if reason[0] != 'contact' else 'contact ' + reason[1]
        self.fail[key] += 1
        if len(self.first_fail) < 30 and reason[0] != 'joint':
            self.first_fail.append(reason)
        return False, reason

    def edge(self, qa, qb):
        """Joint-linear edge with steps of at most 0.02 rad (any joint, waist included) and part tip steps of at most 1 mm."""
        oa, Ra = self.part_pose(qa)
        Va = part_verts(D2)
        Rmax = float(np.max(np.linalg.norm(Va - oa, axis=1)))
        ob, Rb = self.part_pose(qb)
        theta = Rot.from_matrix(Rb @ Ra.T).magnitude()
        n = max(1, math.ceil(np.max(np.abs(qb - qa)) / 0.02), math.ceil((np.linalg.norm(ob - oa) + theta * Rmax) / 0.001))
        for s in range(1, n + 1):
            ok, r = self.check(qa + (qb - qa) * s / n)
            if not ok:
                return False, r, n
        return True, None, n


def jac8(chk, q8, eps=1e-5):
    p0, R0 = chk.part_pose(q8)
    J = np.zeros((6, len(q8)))
    for j in range(len(q8)):
        qd = q8.copy(); qd[j] += eps
        p1, R1 = chk.part_pose(qd)
        J[:3, j] = (p1 - p0) / eps
        J[3:, j] = Rot.from_matrix(R1 @ R0.T).as_rotvec() / eps
    return p0, R0, J


def retract_target(chk, q8, rng, delta=0.002):
    """6-D task step: part pulled back along -x (out of the mouth), orientation held; spare 2 DOF randomised."""
    _, _, J = jac8(chk, q8)
    Jp = np.linalg.pinv(J, rcond=1e-6)
    e = np.zeros(6); e[0] = -delta
    dq = Jp @ e
    N = np.eye(len(q8)) - Jp @ J
    z = rng.standard_normal(len(q8))
    z *= 0.05 / max(np.abs(N @ z).max(), 1e-9)
    qn = q8 + dq + N @ z
    lo = np.r_[pl.arm.ranges[0], WY_LO, ROLL_LO]; hi = np.r_[pl.arm.ranges[1], WY_HI, ROLL_HI]
    return np.clip(qn, lo, hi)


LO8 = np.r_[pl.arm.ranges[0] + JM, WY_LO, ROLL_LO]
HI8 = np.r_[pl.arm.ranges[1] - JM, WY_HI, ROLL_HI]


def ik_seeded(chk, wrist_p, wrist_R, seeds):
    """Arm IK (pl.arm.solve) from each seed (8-D); returns valid, distinct 8-D solutions."""
    out = []
    for s in seeds:
        q = chk.q50(s)
        q[36:43] = s[:7]
        try:
            c = np.asarray(pl.arm.solve(q, wrist_p, wrist_R), float)
        except IPL.Unreachable:
            continue
        q8 = np.r_[c[36:43], s[7], (s[8] if len(s) > 8 else chk.roll)]
        if any(np.max(np.abs(q8 - o)) < 1e-3 for o in out):
            continue
        ok, _ = chk.check(q8)
        if ok:
            out.append(q8)
    return out


class Tree:
    def __init__(self, cap):
        self.Q = np.zeros((cap, NDIM)); self.par = -np.ones(cap, int); self.n = 0

    def add(self, q, par):
        self.Q[self.n] = q; self.par[self.n] = par; self.n += 1
        return self.n - 1

    def chain(self, i):
        out = []
        while i >= 0:
            out.append(self.Q[i].copy()); i = self.par[i]
        return out[::-1]


def extend(chk, tree, qt, step=0.10, stats=None):
    Q = tree.Q[:tree.n]
    i = int(np.argmin(np.max(np.abs(Q - qt), axis=1)))
    qi = Q[i]
    d = qt - qi
    m = float(np.max(np.abs(d)))
    if m < 1e-9:
        return i, True
    if m > step:
        qn, reached = qi + d * (step / m), False
    else:
        qn, reached = qt.copy(), True
    if np.any(qn < LO8) or np.any(qn > HI8):
        qn = np.clip(qn, LO8, HI8)
    ok, r, _ = chk.edge(qi, qn)
    if not ok:
        return None, False
    return tree.add(qn, i), reached


def connect(chk, tree, qt, max_steps=60):
    for _ in range(max_steps):
        idx, reached = extend(chk, tree, qt)
        if idx is None:
            return None
        if reached:
            return idx
    return None


def search(chk, Ta_roots, Tb_roots, rng, max_nodes, max_time, log):
    """Tree 0 (inside, roots = reference knots 14 to 24) and tree 1 (in front). RRT-Connect alternation, 20 percent retraction
    targets for tree 0 and 20 percent goal-bias targets, the rest uniform in the box."""
    t0 = time.time()
    T = [Tree(max_nodes + 2000), Tree(max_nodes + 2000)]
    for q in Ta_roots:
        T[0].add(q, -1)
    for q in Tb_roots:
        T[1].add(q, -1)
    turn = 0
    found = None
    while T[0].n + T[1].n < max_nodes and time.time() - t0 < max_time and found is None:
        A, B = T[turn], T[1 - turn]
        r = rng.random()
        if turn == 0 and r < 0.2:
            qt = retract_target(chk, A.Q[rng.integers(A.n)], rng)
        elif r < 0.4 and B.n > 0:
            qt = B.Q[rng.integers(B.n)].copy()
        else:
            qt = LO8 + (HI8 - LO8) * rng.random(NDIM)
        ia, _ = extend(chk, A, qt)
        if ia is not None:
            ib = connect(chk, B, A.Q[ia])
            if ib is not None:
                pa = A.chain(ia); pb = B.chain(ib)
                path = pa + pb[::-1][1:] if turn == 0 else pb + pa[::-1][1:]
                found = np.array(path)
                # path runs from tree 0 root to tree 1 root
                if turn == 1:
                    found = np.array(path)
        turn = 1 - turn
        if T[0].n % 2000 == 0 and T[0].n:
            pass
    stop = 'found' if found is not None else ('node budget' if T[0].n + T[1].n >= max_nodes else 'time limit')
    stats = dict(stop=stop, nodes_inside=int(T[0].n), nodes_front=int(T[1].n), seconds=round(time.time() - t0, 1),
                 calls=chk.calls, found=found is not None)
    if T[0].n:
        leads = [chk.lead(T[0].Q[i]) for i in range(0, T[0].n, max(1, T[0].n // 400))]
        stats['min_lead_inside_mm'] = round(1e3 * min(l for l in leads if l > 0), 2) if any(l > 0 for l in leads) else None
        stats['min_lead_any_mm'] = round(1e3 * min(leads), 2)
    return found, stats


def reference_roots(chk, knots, arms_by_knot, rng, n_random=40, roll_override=None):
    """Valid root postures at the reference knots: IK with the wrist target TG[k] (INH), seeded from saved arms and random seeds."""
    roots = []
    for k in knots:
        yaw = wy_ramp(k)
        roll = roll_ramp(k) if roll_override is None else roll_override
        seeds = [np.r_[a, yaw, roll] for a in arms_by_knot.get(k, [])]
        seeds += [np.r_[LO8[:7] + (HI8[:7] - LO8[:7]) * rng.random(7), yaw, roll] for _ in range(n_random)]
        sols = ik_seeded(chk, TG[k][0], TG[k][1], seeds)
        for q8 in sols:
            o, R = chk.part_pose(q8)
            anchor = float(np.linalg.norm(o - PARTP[k][:3, 3]) * 1e3)
            roots.append((k, q8, anchor))
    return roots


if __name__ == '__main__':
    print('model ready; classes', Counter(CLS), flush=True)
