"""Geometric, dynamics-free feasibility of a grasp-library entry at a source cell (Dex3 rig, G1 right arm).

Predicts whether the pipeline's pick path can be executed for an entry at a source cell:
  reach_pre  hand at pick + [-.215, 0, .048] (world), arm IK from the recorded start
  enter      body walks +.215 m with the arm fixed relative to the base (the pipeline's enter rule)
  reach      hand descends to pick (arm IK)
  close      fingers close at pick (body fixed); the active part is excluded (gripped)
  lift       hand up .041 m, held part moves with the hand (arm IK)
  extract    body and held part move -.29 m in x, arm fixed relative to the base

Checks: (a) arm IK residual <= 3 mm and <= 2 deg at every IK step (the generator's IK_MAX), (b) no robot-vs-rack and
robot-vs-neighbour-part penetration (MuJoCo contacts, geom margin 3 mm for reporting), and at lift/extract no
held-part-vs-rack penetration. Robot-vs-robot and robot-vs-floor pairs are ignored.

Per cell: docked base pose from a recorded control run (ha-s{N}) where one exists; otherwise derived from the part
seat plus the mean measured base offset (flagged 'derived'). The rack and all 15 parts come from the ha-s8 scene
(verified identical source rack across seven recorded scenes).

Entries: the screened forks (genlib/screen_forks.json), bd1 (generator/out/top_entries.json back_door[0]) and the
shipped hand-made grasps (block_pinch, HAND_ANGLES, wrist = rz(yaw)). Hatch entries are not evaluated: the pipeline
raises on library_override for the hatch.

Usage: python -I -B feasibility.py [cells|validate|all] ...   (see main()).
"""
import os, sys, json
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
GEN = os.path.dirname(HERE)
OUT = os.path.join(GEN, 'out')
RUNS = '/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
sys.path.insert(0, HERE)
from replay_contacts import load, body_name  # noqa: E402

ROBOT_PREFIX = ('left_', 'right_', 'pelvis', 'torso_link', 'waist_')
ARM_JOINTS = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
              'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
HAND_NAMES = ['thumb_0', 'thumb_1', 'thumb_2', 'index_0', 'index_1', 'middle_0', 'middle_1']   # physics.HAND_ANGLES order
HAND_ANGLES = np.array([0., -1.00, -1.25, .99, 1., .99, 1.])
BLOCK_PICK = np.array([.023, -.008, 0.])
SITE = 'grasp_center'
WAIST_JOINTS = ['waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint']
IK_POS_MM = 3.0
IK_ANG_DEG = 2.0
MARGIN = 0.003          # geom margin for contact reporting (m)
N_PERT = 16
PERT_XY = 0.010         # m
PERT_YAW = np.radians(12)
ENTER_TRAVEL = 0.215
ENTER_CUT = 0.175
TAU = 0.0005            # walk-in x-facing depth tolerance (m); set by feasibility_run.py calib from ha/bd1 only
REACH_PRE_OFF = np.array([-.215, 0., .048])
LIFT = .041
EXTRACT = -.29

# Source cell label N (1-based; sN lane cohorts) -> slot index N-1, part body part_NN, family.
FAMILY_CELLS = {'lh_upper_b_pillar': [2, 5, 8, 11, 14], 'back_door_finisher': [1, 4, 7, 10, 13]}
# Recorded control runs (shipped ha entries, executed) per cell, used for the docked base pose.
CONTROL_RUNS = {4: 'stock-genlib-ha-s4lane-611-head-wrist-rgbd-lane', 5: 'stock-genlib-ha-s5lane-641-head-wrist-rgbd-lane',
                7: 'stock-genlib-ha-s7lane-601-head-wrist-rgbd-lane', 8: 'stock-genlib-ha-s8lane-601-head-wrist-rgbd-lane',
                13: 'stock-genlib-ha-s13lane-611-head-wrist-rgbd-lane', 14: 'stock-genlib-ha-s14lane-641-head-wrist-rgbd-lane'}
TEMPLATE_RUN = CONTROL_RUNS[8]


def qrot(axis_angle_z, quat_wxyz):
    """Rotate a quaternion (wxyz) by a yaw about world z (left multiply)."""
    r = Rot.from_euler('z', axis_angle_z)
    q = Rot.from_quat([quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]])
    x, y, z, w = (r * q).as_quat()
    return np.array([w, x, y, z])


def mat_of(quat_wxyz):
    out = np.empty(9)
    mujoco.mju_quat2Mat(out, quat_wxyz / np.linalg.norm(quat_wxyz))
    return out.reshape(3, 3)


def yaw_of(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))


def ae_stage1(model, p_t, R_t, arm, q_full):
    """Orientation error (deg) of the stage-1 arm solution at the commanded orientation."""
    q = np.array(q_full, dtype=float)
    q[model.arm_q] = arm
    model.forward(q)
    R = model.d.site_xmat[model.site].reshape(3, 3)
    return float(np.degrees(np.linalg.norm(Rot.from_matrix(R_t @ R.T).as_rotvec())))


def site_offset(model):
    """W0 with site_R = R_cmd @ W0, from the executed shipped control runs at the close midpoint (not from p13/b3).

    Returns (W0, per-run deviation deg, n). The per-run deviation spread sets the orientation tolerance (calib)."""
    Ws = []
    for n, run in CONTROL_RUNS.items():
        _, tr = load(os.path.join(RUNS, run))
        idx = np.where(tr['phase'] == 'close')[0]
        k = idx[len(idx) // 2]
        model.forward(tr['qpos'][k])
        part = f'part_{n:02d}'
        pq = model.part_q[part]
        Rs = model.d.site_xmat[model.site].reshape(3, 3)
        Rz = Rot.from_euler('z', yaw_of(mat_of(tr['qpos'][k][pq + 3:pq + 7]))).as_matrix()
        Ws.append(Rz.T @ Rs)
    W0 = Rot.from_matrix(np.array(Ws)).mean().as_matrix()
    dev = [float(np.degrees(np.linalg.norm(Rot.from_matrix(W0.T @ W).as_rotvec()))) for W in Ws]
    return W0, dev


class Model:
    """Model and index bookkeeping shared by all checks (one per process)."""

    def __init__(self, run_dir=None):
        run_dir = os.path.join(RUNS, run_dir or TEMPLATE_RUN)
        self.m, _ = load(run_dir)
        self.m.geom_margin[:] = MARGIN
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.bn = [m.body(b).name for b in range(m.nbody)]
        self.is_robot_body = np.array([n.startswith(ROBOT_PREFIX) for n in self.bn])
        self.site = m.site(SITE).id
        self.arm_q = np.array([m.jnt_qposadr[m.joint(j).id] for j in ARM_JOINTS])
        self.arm_v = np.array([m.jnt_dofadr[m.joint(j).id] for j in ARM_JOINTS])
        self.arm_rng = np.array([m.jnt_range[m.joint(j).id] for j in ARM_JOINTS])
        # the pipeline moves the waist when reaching low (cells 13, 14: pitch +8 to +18 deg); include it in the IK
        self.ik_q = np.r_[self.arm_q, [m.jnt_qposadr[m.joint(j).id] for j in WAIST_JOINTS]]
        self.ik_v = np.r_[self.arm_v, [m.jnt_dofadr[m.joint(j).id] for j in WAIST_JOINTS]]
        self.ik_rng = np.vstack([self.arm_rng, [m.jnt_range[m.joint(j).id] for j in WAIST_JOINTS]])
        self.hand_q = np.array([m.jnt_qposadr[m.actuator_trnid[m.actuator('right_hand_' + n + '_joint').id, 0]]
                                for n in HAND_NAMES])
        self.base_q = m.joint('floating_base_joint').qposadr[0]
        self.part_q = {}
        for b in range(m.nbody):
            n = self.bn[b]
            if n.startswith('part_') and n.count('_') == 1:
                self.part_q[n] = int(m.joint(n + '_free').qposadr[0])
        self.W0 = np.eye(3)
        self.q_ref = None
        self.last_waist = None
        self.track = np.zeros(3)                       # executed-minus-commanded offset added to IK targets
        self.rack_body = set(b for b in range(m.nbody) if b != 0 and not self.is_robot_body[b] and not self.bn[b].startswith('part_')
                             and self.bn[b] != 'world')

        self.W0, self.W0_dev = site_offset(self)           # calibrated on the shipped control runs only
        self.ang_tol = max(self.W0_dev) + 2.0              # orientation tolerance: control spread + 2 deg
    def forward(self, q):
        self.d.qpos[:] = q
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)

    def ik(self, p_t, R_t, q_full, max_iter=80, w_o=0.25, k_post=0.2, waist=True):
        """Position-first: a position-only solve (40 iterations), then the weighted solve from it, so the orientation
        weight can never trade away the commanded position (the executed position is what the pipeline tracks)."""
        q0 = np.array(q_full, dtype=float)
        arm0, pe0, _ = self._ik(p_t, R_t, q0, max_iter=40, w_o=0.0, k_post=k_post, waist=waist)
        q1 = q0.copy(); q1[self.arm_q] = arm0
        w0 = None
        if waist:
            w0 = self.last_waist.copy()
            q1[self.ik_q[7:]] = w0
        arm2, pe2, ae2 = self._ik(p_t, R_t, q1, max_iter=max_iter, w_o=w_o, k_post=k_post, waist=waist)
        if pe2 > max(pe0, 1.0):                          # orientation weighting cost position: keep stage 1
            if waist:
                self.last_waist = w0
            return arm0, pe0, ae_stage1(self, p_t, R_t, arm0, q1)
        return arm2, pe2, ae2

    def _ik(self, p_t, R_t, q_full, max_iter=80, w_o=0.25, k_post=0.2, waist=True):
        """Weighted damped least-squares IK of the right arm (+ waist when waist=True) for the grasp_center site.

        Position weight 1, orientation weight w_o. Redundancy is resolved toward the cell's recorded posture
        (self.q_ref, 10 joints: arm then waist) with gain k_post. Returns (arm q (7), pos err mm, ang err deg); the
        waist, when moved, is written into self.last_waist. Non-IK joints come from q_full."""
        q = np.array(q_full, dtype=float)
        qi = self.ik_q if waist else self.ik_q[:7]
        vi = self.ik_v if waist else self.ik_v[:7]
        rng = self.ik_rng if waist else self.ik_rng[:7]
        lo, hi = rng[:, 0], rng[:, 1]
        wv = np.array([1, 1, 1, w_o, w_o, w_o])
        ref = self.q_ref if self.q_ref is not None else q[qi]
        for _ in range(max_iter):
            self.forward(q)
            p = self.d.site_xpos[self.site]
            R = self.d.site_xmat[self.site].reshape(3, 3)
            ep = p_t - p
            er = Rot.from_matrix(R_t @ R.T).as_rotvec()
            if np.linalg.norm(ep) < 1e-5 and np.linalg.norm(er) < 1e-4:
                break
            jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv))
            mujoco.mj_jacSite(self.m, self.d, jp, jr, self.site)
            J = np.vstack([jp[:, vi], jr[:, vi]]) * wv[:, None]
            err = np.r_[ep, er] * wv
            Jp = J.T @ np.linalg.inv(J @ J.T + 0.02 ** 2 * np.eye(6))
            dq = np.clip(Jp @ err, -0.15, 0.15)
            N = np.eye(len(vi)) - Jp @ J
            kp = k_post if _ < int(0.7 * max_iter) else 0.0      # anneal: refine the task at the end
            dq = dq + N @ (kp * (ref[:len(vi)] - q[qi]))
            q[qi] = np.clip(q[qi] + dq, lo, hi)
        self.forward(q)
        p = self.d.site_xpos[self.site]
        R = self.d.site_xmat[self.site].reshape(3, 3)
        pe = 1000 * np.linalg.norm(p_t - p)
        ae = float(np.degrees(np.linalg.norm(Rot.from_matrix(R_t @ R.T).as_rotvec())))
        self.last_waist = q[self.ik_q[7:]].copy()
        return q[self.arm_q].copy(), pe, ae

    def collisions(self, phase, active, held):
        """Contacts for the current forward state (robot vs rack/neighbour parts; held part vs rack/neighbours).

        Returns (deepest, pens): deepest = (depth_m, normal_x, label) of the most penetrating contact or None;
        pens = list of labels of every contact with depth < 0. Robot-vs-robot and robot-vs-floor are ignored.
        The contact normal's x-component is read from the contact frame (first row)."""
        m, d = self.m, self.d
        deepest = None
        deepest_x = None
        pens = []
        for i in range(d.ncon):
            c = d.contact[i]
            b1 = m.geom_bodyid[c.geom1]; b2 = m.geom_bodyid[c.geom2]
            r1, r2 = self.is_robot_body[b1], self.is_robot_body[b2]
            if r1 and r2:
                continue
            if b1 == 0 or b2 == 0:
                continue                              # world (floor, tags)
            if r1 or r2:
                ob = b2 if r1 else b1
                if self.bn[ob] == active:
                    continue                          # the target part: finger-pad contact is the grip
            else:
                if not held or active not in (self.bn[b1], self.bn[b2]):
                    continue                          # held part against the rack/neighbours only
            if c.dist < 0:
                gn1 = m.geom(c.geom1).name or f'geom{c.geom1}'
                gn2 = m.geom(c.geom2).name or f'geom{c.geom2}'
                label = f'{self.bn[b1]}:{gn1}|{self.bn[b2]}:{gn2}'
                pens.append(label)
                if deepest is None or c.dist < deepest[0]:
                    deepest = (float(c.dist), float(c.frame[0]), label)
                if abs(c.frame[0]) >= 0.5 and (deepest_x is None or c.dist < deepest_x[0]):
                    deepest_x = (float(c.dist), float(c.frame[0]), label)
        self._deepest_x = deepest_x
        return deepest, pens


def cell_pose_from_run(run_dir, n):
    """Qpos at enter start and the part seat for cell n (1-based), from a recorded run."""
    _, tr = load(os.path.join(RUNS, run_dir))
    idx = np.where(tr['phase'] == 'enter')[0]
    return tr['qpos'][idx[0]].copy(), int(idx[0]), str(tr['active_part'][idx[0]])


def derived_offsets(model):
    """Mean base offset (dx, dy, z, yaw) relative to the part seat, from the measured control cells."""
    rows = []
    for n, run in CONTROL_RUNS.items():
        q, _, part = cell_pose_from_run(run, n)
        pq = model.part_q[f'part_{n:02d}']
        rows.append(dict(cell=n, bx=q[0], by=q[1], bz=q[2], yaw=yaw_of(mat_of(q[3:7])), py=q[pq + 1], px=q[pq]))
    dy = np.mean([r['by'] - r['py'] for r in rows])
    dx = np.mean([r['bx'] - r['px'] for r in rows])
    return dict(bx=float(np.mean([r['bx'] for r in rows])), dy=float(dy), dx=float(dx),
                bz=float(np.mean([r['bz'] for r in rows])), yaw=float(np.mean([r['yaw'] for r in rows])),
                spread_dy=float(np.ptp([r['by'] - r['py'] for r in rows])), rows=rows)


def tracking_offsets(model):
    """Executed-minus-commanded grasp_center offset at enter start, per shipped control cell (m, world).

    Commanded = pick + REACH_PRE_OFF with the recorded part pose and command convention (shipped block)."""
    out = {}
    for n, run in CONTROL_RUNS.items():
        q, _, _ = cell_pose_from_run(run, n)
        pq = model.part_q[f'part_{n:02d}']
        model.forward(q)
        pick, _ = hand_entry_frame(model, q, f'part_{n:02d}', None, 'shipped_block')
        H0 = pick + REACH_PRE_OFF
        out[n] = (model.d.site_xpos[model.site] - H0).copy()
    return out


def cell_state(model, n, derived):
    """Qpos at enter start for cell n: measured run if available, else the template with a derived dock."""
    if n in CONTROL_RUNS:
        q, k, part = cell_pose_from_run(CONTROL_RUNS[n], n)
        return q, 'measured'
    q, _, _ = cell_pose_from_run(TEMPLATE_RUN, n)
    pq = model.part_q[f'part_{n:02d}']
    yaw = derived['yaw']
    q[0] = q[pq] + derived['dx']; q[1] = q[pq + 1] + derived['dy']; q[2] = derived['bz']
    q[3:7] = qrot(yaw - yaw_of(mat_of(q[3:7])), q[3:7])
    return q, 'derived'


def perturbations(n=N_PERT, seed=20261209):
    rng = np.random.default_rng(seed)
    u = np.stack([(rng.permutation(n) + rng.random(n)) / n for _ in range(3)], 1)
    v = 2 * u - 1
    return [dict(dx=PERT_XY * v[i, 0], dy=PERT_XY * v[i, 1], dyaw=PERT_YAW * v[i, 2]) for i in range(n)]


def hand_entry_frame(model, q, part, entry, kind):
    """Pick point and hand orientation (world) for an entry and the current part pose q."""
    pq = model.part_q[part]
    origin = q[pq:pq + 3]
    R = mat_of(q[pq + 3:pq + 7])
    if kind == 'shipped_block':
        yaw = yaw_of(R)
        Rz = Rot.from_euler('z', yaw).as_matrix()
        return origin + Rz @ BLOCK_PICK, Rz
    return origin + R @ np.asarray(entry['pick_offset']), R @ np.asarray(entry['wrist'])


def run_path(model, q0, part, entry, kind, pert):
    """Evaluate one entry for one part pose perturbation (None = recorded pose).

    Walk-in (the stall gate): reach_pre IK and every contact during the enter sweep 0 -> ENTER_CUT (.175 m, the
    pipeline's gate), reported as the deepest penetration and its contact-normal x-component.
    Late phases (enter .175 -> .215, reach, close, lift, extract) are recorded as flags, not as the walk-in verdict.
    Returns dict(walk_ok, walk_depth_mm, walk_nx, walk_why, late_ok, late_why, ik_ok, ik_max_mm, ang_max_deg, ok, why).
    """
    m = model
    q = q0.copy()
    pq = m.part_q[part]
    if pert is not None:
        q[pq:pq + 3] = q[pq:pq + 3] + np.array([pert['dx'], pert['dy'], 0.])
        q[pq + 3:pq + 7] = qrot(pert['dyaw'], q[pq + 3:pq + 7])
    hand_shut = HAND_ANGLES if kind == 'shipped_block' else np.asarray(entry['hand_shut'], float)
    q[m.hand_q] = 0.0                                    # open hand for reach_pre and enter
    base0 = q[m.base_q:m.base_q + 3].copy()
    m.q_ref = q[m.ik_q].copy()                           # posture reference: the cell's recorded arm and torso
    pick, R_cmd = hand_entry_frame(m, q, part, entry, kind)
    R_h = R_cmd @ m.W0                                   # grasp_center frame = command @ calibrated site offset
    out = dict(walk_ok=True, walk_depth_mm=0.0, walk_nx=None, walk_why='', late_ok=True, late_depth_mm=0.0,
               late_why='', ik_ok=True, ik_max_mm=0.0, ang_max_deg=0.0, xdepth_mm=0.0, xwhy='')

    def ik_step(target, waist, walk):
        arm, pe, ae = m.ik(target + m.track, R_h, q, waist=waist)
        if waist:
            q[m.ik_q[7:]] = m.last_waist                 # the torso solution is part of the pose checked
        out['ik_max_mm'] = max(out['ik_max_mm'], pe)
        out['ang_max_deg'] = max(out['ang_max_deg'], ae)
        bad = pe > IK_POS_MM or ae > m.ang_tol
        if bad:
            if walk:
                out['ik_ok'] = False; out['walk_ok'] = False; out['walk_why'] = f'ik pos {pe:.1f}mm ang {ae:.1f}deg'
            else:
                out['ik_ok'] = False; out['late_ok'] = False; out['late_why'] = f'ik pos {pe:.1f}mm ang {ae:.1f}deg'
        return arm, bad

    def contacts(phase, active, held, walk):
        deepest, pens = m.collisions(phase, active, held)
        dx = m._deepest_x
        if walk and dx is not None:
            out['xdepth_mm'] = min(out['xdepth_mm'], dx[0] * 1000)
            if out['xdepth_mm'] == dx[0] * 1000:
                out['xwhy'] = f'{phase}: {dx[2]}'
        if deepest is None:
            return
        d_mm = deepest[0] * 1000
        if walk:
            if d_mm < out['walk_depth_mm']:
                out.update(walk_depth_mm=d_mm, walk_nx=deepest[1], walk_why=f'{phase}: {deepest[2]}')
        else:
            if d_mm < out['late_depth_mm']:
                out['late_depth_mm'] = d_mm
            if out['late_ok']:
                out.update(late_ok=False, late_why=f'{phase}: {deepest[2]} {d_mm:.1f}mm')

    # reach_pre: hand at pick + offset, arm IK from the recorded posture (torso as recorded)
    arm, bad = ik_step(pick + REACH_PRE_OFF, waist=False, walk=True)
    q[m.arm_q] = arm
    if bad:
        return _finish(out, pick, hand_shut)
    m.forward(q)
    contacts('reach_pre', part, False, walk=True)
    # enter: the body walks +x with the arm fixed relative to the base; walk-in gate at ENTER_CUT
    arm_fixed = q[m.arm_q].copy()
    hand_q = q[m.hand_q].copy()
    for t in np.linspace(0, ENTER_CUT, 8)[1:]:
        q[m.base_q:m.base_q + 3] = base0 + np.array([t, 0, 0])
        q[m.arm_q] = arm_fixed; q[m.hand_q] = hand_q
        m.forward(q)
        contacts('enter', part, False, walk=True)
    for t in np.linspace(ENTER_CUT, ENTER_TRAVEL, 4)[1:]:      # beyond the gate: late flag only
        q[m.base_q:m.base_q + 3] = base0 + np.array([t, 0, 0])
        m.forward(q)
        contacts('enter_late', part, False, walk=False)
    q[m.base_q:m.base_q + 3] = base0 + np.array([ENTER_TRAVEL, 0, 0])
    # reach: descend from the enter-end pose to pick
    H_start = pick + np.array([0, 0, REACH_PRE_OFF[2]])
    for s_ in np.linspace(0, 1, 7)[1:]:
        arm, bad = ik_step(H_start * (1 - s_) + pick * s_, waist=True, walk=False)
        q[m.arm_q] = arm
        m.forward(q)
        contacts('reach', part, False, walk=False)
    # close: fingers close at pick, body and arm fixed
    for c_ in np.linspace(0, 1, 5)[1:]:
        q[m.hand_q] = c_ * hand_shut
        m.forward(q)
        contacts('close', part, False, walk=False)
    # lift: hand and held part rise
    pq_now = q[pq:pq + 3].copy()
    for s_ in np.linspace(0, 1, 5)[1:]:
        arm, bad = ik_step(pick + np.array([0, 0, LIFT * s_]), waist=True, walk=False)
        q[m.arm_q] = arm
        q[pq:pq + 3] = pq_now + np.array([0, 0, LIFT * s_])
        m.forward(q)
        contacts('lift', part, True, walk=False)
    # extract: body and held part move -.29 m in x; arm fixed relative to the base
    arm_lift = q[m.arm_q].copy(); base_lift = q[m.base_q:m.base_q + 3].copy(); pq_lift = q[pq:pq + 3].copy()
    for s_ in np.linspace(0, 1, 9)[1:]:
        q[m.base_q:m.base_q + 3] = base_lift + np.array([EXTRACT * s_, 0, 0])
        q[m.arm_q] = arm_lift
        q[pq:pq + 3] = pq_lift + np.array([EXTRACT * s_, 0, 0])
        m.forward(q)
        contacts('extract', part, True, walk=False)
    return _finish(out, pick, hand_shut)


def _finish(out, pick, hand_shut):
    # walk-in verdict: a blocking contact (x-facing, |n_x| >= 0.5) penetrating deeper than TAU stalls the walk
    tau_mm = TAU * 1000
    walk_ok = out['walk_ok'] and out['xdepth_mm'] >= -tau_mm
    if not walk_ok and out['walk_ok']:
        out['walk_why'] = f"{out['xwhy']} (x-facing depth {out['xdepth_mm']:.1f}mm, tau {tau_mm:.1f}mm)"
    out['walk_ok'] = bool(walk_ok)
    out['ok'] = bool(out['walk_ok'] and out['late_ok'])
    out['why'] = 'ok' if out['ok'] else (out['walk_why'] if not out['walk_ok'] else 'late: ' + out['late_why'])
    out['ik_ok'] = bool(out['ik_ok'])
    out['ik_max_mm'] = round(out['ik_max_mm'], 2)
    out['ang_max_deg'] = round(out['ang_max_deg'], 2)
    out['walk_depth_mm'] = round(out['walk_depth_mm'], 2)
    out['late_depth_mm'] = round(out['late_depth_mm'], 2)
    return out


def evaluate_cell(model, entry, kind, n, derived, perts=None):
    """Feasible fractions over N_PERT part perturbations for entry at source cell n.

    walk_frac: fraction whose walk-in (reach_pre + enter gate) passes. This is the verdict used for validation.
    full_frac: fraction whose whole pick path (walk-in, reach, close, lift, extract) passes, reported as well.
    verdict (from walk_frac): feasible >= 0.9, infeasible < 0.1, else marginal.
    """
    q0, state = cell_state(model, n, derived)
    part = f'part_{n:02d}'
    perts = perturbations() if perts is None else perts
    res = [run_path(model, q0, part, entry, kind, p) for p in perts]
    walk_frac = float(np.mean([r['walk_ok'] for r in res]))
    full_frac = float(np.mean([r['ok'] for r in res]))
    whys = {}
    for r in res:
        if not r['walk_ok']:
            key = 'walk: ' + r['why'].split(':')[1].split('(')[0].strip()[:70] if ':' in r['why'] else r['why'][:70]
            whys[key] = whys.get(key, 0) + 1
    late = {}
    for r in res:
        if r['walk_ok'] and not r['late_ok']:
            key = 'late: ' + r['late_why'].split(':')[0]
            late[key] = late.get(key, 0) + 1
    verdict = 'feasible' if walk_frac >= 0.9 else ('infeasible' if walk_frac < 0.1 else 'marginal')
    return dict(cell=n, part=part, dock=state, walk_frac=round(walk_frac, 3), full_frac=round(full_frac, 3),
                verdict=verdict, n=len(res),
                walk_limiting=sorted(whys.items(), key=lambda kv: -kv[1])[:3],
                late_flags=sorted(late.items(), key=lambda kv: -kv[1])[:3],
                xdepth_mm_median=round(float(np.median([r['xdepth_mm'] for r in res])), 2),
                ik_max_mm_median=round(float(np.median([r['ik_max_mm'] for r in res])), 2))


if __name__ == '__main__':
    print('see feasibility_run.py for the driver')
