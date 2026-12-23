"""Release contact bench, repaired (TOLERANCE_NOTES section "Release contact bench: addendum before any counted run").

BENCH ONLY: fixed-base test instrument. It says nothing about balance.

One case per process. Stages:
  rest    start, settle 1.0 s, opening (registered order), 0.5 s hold. Writes the rest pose (the policy-side planning input)
          and the raw log. No exit.
  search  exit search, kinematic only (no contact simulation). Planning pose from --plan nominal:<rest json> (policy side) or
          oracle:<rest state npy> (true end state, labelled ORACLE). Joint-limit-aware IK (margin 0.03 rad, smallest singular
          value 0.045). 200 straight directions, then +-5 deg rotations about X, Y, Z for the best 10, then a +-3 deg ring
          around the best (registered). Writes the candidate table and the best two.
  run     start, settle 1.0 s, opening, exit (spec from --exit-spec, planned from the planning pose in the spec), 0.5 s hold,
          placement evaluator. Options: --draw (registered release-pose draw), --offset (hand-frame part offset),
          --control no_open | no_shelf.

Where truth enters: the simulator start state after the settle (start control), the oracle plan (only with --plan oracle:*),
the realised part motion used for the report, and the placement evaluator. The finger commands, the wrist path and the exit
planning use CAD geometry, the planning pose, the release row and joint limits.

Helper modules: the replay fixture (escape2.py and its chain, stance yaw9.py, the release row npz) is a scratch copy passed
with --fixture or RELEASE_FIXTURE. It is not in the repository.
"""
import argparse, hashlib, json, os, sys, time

ap = argparse.ArgumentParser()
ap.add_argument('--fixture', default=os.environ.get('RELEASE_FIXTURE'))
ap.add_argument('--stage', choices=['rest', 'search', 'run', 'diag'], required=True)
ap.add_argument('--start', choices=['legacy', 'route'], required=True)
ap.add_argument('--route-row', default='route_s4_v3.npz')
ap.add_argument('--row', type=int, default=-1, help='route row (test case 1 = last row)')
ap.add_argument('--b', type=float, default=3.0)
ap.add_argument('--order', choices=['A', 'B', 'C', 'D'], default='D')
ap.add_argument('--ik', choices=['limit', 'legacy'], default='limit', help='legacy: old unconstrained online IK, reproduction only')
ap.add_argument('--plan', default=None, help='search: nominal:<rest json> or oracle:<rest state npy>')
ap.add_argument('--exit-spec', default=None, help='run: json with dir, axis, ang, length_mm, plan, plan_file')
ap.add_argument('--draw', type=int, default=-1)
ap.add_argument('--offset', default=None, help='dy,dz (mm), dyaw,dpitch (deg), hand frame at the hand origin')
ap.add_argument('--control', choices=['none', 'no_open', 'no_shelf'], default='none')
ap.add_argument('--out', required=True, help='summary json (scratch, not committed)')
ap.add_argument('--raw', required=True, help='raw log dir (mktemp store, outside the repository)')
ap.add_argument('--tag', default='case')
ap.add_argument('--inh', choices=['settled', 'planner'], default='settled', help='route start: in-hand relation (settled grip of the old state, or the planner value)')
ap.add_argument('--route-hold', choices=['bias', 'kinematic'], default='bias', help='route start: legs and waist by gravity feedforward or prescribed each step')
args = ap.parse_args()

T_WALL0 = time.time()
HERE = os.path.dirname(os.path.abspath(__file__))
FIX = os.path.abspath(args.fixture)
os.chdir(FIX)
sys.path.insert(0, FIX)
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot

# ---- replay fixture: model, control helpers, index sets (M, D, QA, DOF, FI, RA, Kp, Kd, LIM, POST, TC, ...)
exec(open('escape2.py').read().split('\ndef main():')[0])
assert abs(float(M.opt.timestep) - 0.001) < 1e-12, 'bench assumes 1 ms steps'
from trimstack import insert_bench as IB
from trimstack.place_eval import score as PE_SCORE
from trimstack.job import ROOT
SLOTS0 = IB.dest_slots(ROOT)
_argv, _cwd = sys.argv, os.getcwd()
sys.argv = ['yaw9.py', 'INH', '/dev/null']; os.chdir(os.path.join(FIX, 'stance_py')); sys.path.insert(0, os.path.join(FIX, 'stance_py'))
_g = {}; exec(open('yaw9.py').read().split('TOT = ')[0], _g)
os.chdir(_cwd); sys.argv = _argv
INH = np.asarray(_g['S'].INH, float); pelvis = _g['pelvis']
WAIST_REL = np.array([0.15, -0.20, -0.08])      # waist yaw, roll, pitch of the stance B release (route columns; pitch fixed)

cm_all = (M.geom_contype | M.geom_conaffinity) != 0
HAND_SET = set(int(g) for g in HANDG if M.body(M.geom_bodyid[g]).name != 'right_elbow_link')
HAND_G = np.array(sorted(HAND_SET), int)
PART_SET = set(int(g) for g in PARTG)
PART_G = np.array(sorted(g for g in PARTG if cm_all[g]), int)
RACK_SET = set(int(g) for g in range(M.ngeom) if (M.geom(g).name or '').startswith('target') and cm_all[g])
KIT_SET = set(int(g) for g in range(M.ngeom) if cm_all[g] and g not in PART_SET and g not in HAND_SET and g not in RACK_SET
              and (M.body(M.geom_bodyid[g]).name.startswith('source') or M.body(M.geom_bodyid[g]).name.startswith('part_S')))
OBS_RK_G = np.array(sorted(RACK_SET | KIT_SET), int)
OBS_RK_SET = set(int(g) for g in OBS_RK_G)
SHELF_G = int(M.geom('target_row1_shelf').id)
ARM_LINK_G = np.array([g for g in range(M.ngeom) if cm_all[g] and M.body(M.geom_bodyid[g]).name.startswith(
    ('right_shoulder', 'right_elbow', 'right_wrist'))], int)
ROBOT_OTHER_G = np.array([g for g in range(M.ngeom) if cm_all[g] and not M.body(M.geom_bodyid[g]).name.startswith(
    ('right_', 'part', 'target', 'source'))], int)
WRIST_BODY = mj.mj_name2id(M, mj.mjtObj.mjOBJ_BODY, 'right_wrist_yaw_link')
ARM_Q = np.array(QA[RA], int)            # qpos addresses of the 7 right arm joints (actuator order RA)
FIN_Q = np.array(QA[FI], int)
NONARM = [i for i in range(43) if i not in FI and i not in RA]
def _jr(qadr):
    jj = [j for j in range(M.njnt) if M.jnt_qposadr[j] == qadr][0]
    return float(M.jnt_range[jj][0]), float(M.jnt_range[jj][1])
LO_ARM = np.array([_jr(a)[0] for a in ARM_Q]); HI_ARM = np.array([_jr(a)[1] for a in ARM_Q])
LO_F = np.array([_jr(a)[0] for a in FIN_Q])
JMARGIN = 0.03; SV_MIN = 0.045
POST_F = np.array(POST, float)
TGT_OPEN = POST_F.copy(); TGT_OPEN[0], TGT_OPEN[1], TGT_OPEN[2] = LO_F[0], LO_F[1], LO_F[2]
ORDER_LABEL = dict(A='thumb_first', B='middle_index_first', C='all_together', D='old_thumb0_first')
OPEN_DUR = dict(A=1.0, B=1.0, C=1.0, D=0.3)[args.order]
L_MAX = 160.0; HR_OUT = 50.0; HR_PRIMARY = 5.0; HR_FALLBACK = 3.0; HP_GATE = 3.0; AB_GATE = 5.0; STEP = 2.0

os.makedirs(args.raw, exist_ok=True)
RAW_LOG = []; EVENTS = []; INVALID = []
RACK_SHIFT = np.zeros(3)
def masks_hash():
    h = hashlib.sha256()
    h.update(np.asarray(M.geom_friction, float).tobytes()); h.update(np.asarray(M.geom_contype).tobytes())
    h.update(np.asarray(M.geom_conaffinity).tobytes()); h.update(np.asarray([M.opt.impratio], float).tobytes())
    return h.hexdigest()[:16]
MASK0 = masks_hash()

# =============================================================================================== geometry
def min_pair(gsA, gsB, cut):
    """min distance (m) between two geom sets, pairs within cut only; 1e9 if none; uses the global D (swapped for planning)"""
    if len(gsA) == 0 or len(gsB) == 0: return 1e9
    cA = D.geom_xpos[gsA]; cB = D.geom_xpos[gsB]
    gap = np.linalg.norm(cA[:, None] - cB[None], axis=-1) - M.geom_rbound[gsA][:, None] - M.geom_rbound[gsB][None]
    ia, ib = np.where(gap < cut)
    best = 1e9; ft = np.zeros(6)
    for a, b_ in zip(ia, ib):
        dd = mj.mj_geomDistance(M, D, int(gsA[a]), int(gsB[b_]), cut, ft)
        if dd < best: best = dd
    return best

def hand_rack_mm(): return min_pair(HAND_G, OBS_RK_G, 0.035) * 1e3
def hand_part_mm(geoms): return min_pair(np.asarray(geoms, int), PART_G, 0.02) * 1e3 if len(geoms) else 1e9
def arm_body_mm(): return min_pair(ARM_LINK_G, ROBOT_OTHER_G, 0.02) * 1e3

def wrist_T(Dx):
    mj.mj_kinematics(M, Dx); T = np.eye(4); T[:3, 3] = Dx.xpos[WRIST_BODY]; T[:3, :3] = Dx.xmat[WRIST_BODY].reshape(3, 3); return T
def part_T(Dx):
    p = Dx.qpos[TC.PART_ADR:TC.PART_ADR + 3]; q = Dx.qpos[TC.PART_ADR + 3:TC.PART_ADR + 7]
    T = np.eye(4); T[:3, 3] = p; T[:3, :3] = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix(); return T
def set_part_T(Dx, T):
    q = Rot.from_matrix(T[:3, :3]).as_quat()
    Dx.qpos[TC.PART_ADR:TC.PART_ADR + 3] = T[:3, 3]; Dx.qpos[TC.PART_ADR + 3:TC.PART_ADR + 7] = [q[3], q[0], q[1], q[2]]
def tilt_deg(T, ref): return float(np.degrees(np.linalg.norm(Rot.from_matrix(T[:3, :3] @ ref[:3, :3].T).as_rotvec())))
def min_clear_part_shelf():
    mj.mj_kinematics(M, D); ft = np.zeros(6)
    return min(mj.mj_geomDistance(M, D, int(g), SHELF_G, 0.3, ft) for g in PART_G) * 1e3

def contact_summary(Dx):
    fr = np.zeros(6)
    out = dict(hand=0.0, rack=0.0, kit=0.0, pen_mm=0.0, thumb=False, fingers=0, n_hand_contacts=0)
    for c in range(Dx.ncon):
        con = Dx.contact[c]; g1, g2 = int(con.geom1), int(con.geom2)
        rel = (g1 in PART_SET) or (g2 in PART_SET)
        if not rel:
            if con.dist < 0 and ((g1 in HAND_SET or g2 in HAND_SET) and (g1 in OBS_RK_SET or g2 in OBS_RK_SET)):
                out['pen_mm'] = max(out['pen_mm'], -float(con.dist) * 1e3)
            continue
        o = g2 if g1 in PART_SET else g1
        if (g1 in PART_SET) and (g2 in PART_SET): continue
        if con.dist < 0: out['pen_mm'] = max(out['pen_mm'], -float(con.dist) * 1e3)
        mj.mj_contactForce(M, Dx, c, fr); f = abs(float(fr[0]))
        if o in HAND_SET:
            out['hand'] = max(out['hand'], f); out['n_hand_contacts'] += 1
            if 'thumb' in M.body(M.geom_bodyid[o]).name: out['thumb'] = True
            out['fingers'] += 1
        elif o in RACK_SET: out['rack'] = max(out['rack'], f)
        elif o in KIT_SET: out['kit'] = max(out['kit'], f)
    return out

# =============================================================================================== IK
PD = mj.MjData(M)     # planning data; the simulation D is swapped out while planning
def ik_limit(q0, Tt, base_qpos, iters=60):
    """damped least squares on the wrist pose, clipped to the joint limits +- JMARGIN; clipping is counted, not silent"""
    q = np.array(q0, float); clipped = 0
    for _ in range(iters):
        PD.qpos[:] = base_qpos; PD.qvel[:] = 0; PD.qpos[ARM_Q] = q
        mj.mj_kinematics(M, PD); mj.mj_comPos(M, PD)
        Tc = np.eye(4); Tc[:3, 3] = PD.xpos[WRIST_BODY]; Tc[:3, :3] = PD.xmat[WRIST_BODY].reshape(3, 3)
        ep = Tt[:3, 3] - Tc[:3, 3]; er = Rot.from_matrix(Tt[:3, :3] @ Tc[:3, :3].T).as_rotvec()
        if np.linalg.norm(ep) < 2e-5 and np.linalg.norm(er) < 2e-4: break
        jp = np.zeros((3, M.nv)); jr = np.zeros((3, M.nv)); mj.mj_jacBody(M, PD, jp, jr, WRIST_BODY)
        J = np.vstack([jp, jr])[:, DOF[RA]]
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), np.r_[ep, er])
        qn = q + dq
        cl = np.clip(qn, LO_ARM + JMARGIN, HI_ARM - JMARGIN)
        clipped += int(np.sum(np.abs(cl - qn) > 1e-9)); q = cl
    PD.qpos[:] = base_qpos; PD.qpos[ARM_Q] = q; mj.mj_kinematics(M, PD); mj.mj_comPos(M, PD)
    Tc = np.eye(4); Tc[:3, 3] = PD.xpos[WRIST_BODY]; Tc[:3, :3] = PD.xmat[WRIST_BODY].reshape(3, 3)
    ep = Tt[:3, 3] - Tc[:3, 3]; er = Rot.from_matrix(Tt[:3, :3] @ Tc[:3, :3].T).as_rotvec()
    jp = np.zeros((3, M.nv)); jr = np.zeros((3, M.nv)); mj.mj_jacBody(M, PD, jp, jr, WRIST_BODY)
    J = np.vstack([jp, jr])[:, DOF[RA]]
    sv = np.linalg.svd(J, compute_uv=False)
    return dict(q=q, pos_err_mm=float(np.linalg.norm(ep) * 1e3), rot_err_deg=float(np.degrees(np.linalg.norm(er))),
                sv_min=float(sv.min()), joint_margin=float(np.min(np.minimum(q - LO_ARM, HI_ARM - q))), clipped=clipped)

# =============================================================================================== control law
def ctrl_step(Dx, arm_tgt, fcmd, st):
    """one 1 ms physics step. legacy: the old drop_scn2 law (snapshot hold, stored ctrl, stored finger feedforward).
    route: same structure, with the start state as hold reference and the gravity terms as feedforward (no snapshot)."""
    Dx.qpos[:7] = st['base']; Dx.qvel[:6] = 0
    q = Dx.qpos[QA]; v = Dx.qvel[DOF]
    raw = np.zeros(43); hold = st['hold']
    if st['mode'] == 'legacy':
        raw[NONARM] = st['c0'][NONARM] + Kp[NONARM] * (hold[QA][NONARM] - q[NONARM]) - Kd[NONARM] * v[NONARM]
        raw[FI] = st['ff'][FI] + Kp[FI] * (fcmd[FI] - q[FI]) + pd_damping(Kd[FI], v[FI], np.zeros(7))
    else:
        raw[NONARM] = Dx.qfrc_bias[DOF[NONARM]] + Kp[NONARM] * (hold[QA][NONARM] - q[NONARM]) - Kd[NONARM] * v[NONARM]
        raw[FI] = st['ff'][FI] + Kp[FI] * (fcmd[FI] - q[FI]) + pd_damping(Kd[FI], v[FI], np.zeros(7))   # stored grip feedforward (squeeze)
    raw[RA] = Dx.qfrc_bias[DOF[RA]] + Kp[RA] * (arm_tgt[RA] - q[RA]) - Kd[RA] * v[RA]
    Dx.ctrl[:] = np.clip(raw, -LIM, LIM)
    e = np.zeros(3); qi = np.zeros(4); mj.mju_negQuat(qi, Dx.qpos[3:7]); dq = np.zeros(4)
    mj.mju_mulQuat(dq, qi, st['base_q'][3:7]); mj.mju_quat2Vel(e, dq, 1.)
    Dx.qfrc_applied[:] = 0
    Dx.qfrc_applied[:3] = 2e4 * (st['base'][:3] - Dx.qpos[:3]) - 1.5e3 * Dx.qvel[:3]
    Dx.qfrc_applied[3:6] = 3e3 * e - 150 * Dx.qvel[3:6]
    if st.get('kin'):
        Dx.qpos[QA[NONARM]] = hold[QA][NONARM]; Dx.qvel[DOF[NONARM]] = 0     # prescribed legs and waist (drop_hold3 style)
    mj.mj_step(M, Dx)

STT = dict(pre_open=None)
def log_row(seg, extra=None):
    T = part_T(D); cs = contact_summary(D)
    pre = STT['pre_open'] if STT['pre_open'] is not None else T
    row = dict(t=round(float(D.time), 4), seg=seg, disp_pre_open_mm=round(float(np.linalg.norm(T[:3, 3] - pre[:3, 3])) * 1e3, 3),
               tilt_pre_open_deg=round(tilt_deg(T, pre), 3), z_mm=round(float(T[2, 3]) * 1e3, 3),
               f_hand=round(cs['hand'], 3), f_rack=round(cs['rack'], 3), f_kit=round(cs['kit'], 3), pen_mm=round(cs['pen_mm'], 4))
    if extra: row.update(extra)
    RAW_LOG.append(row)
    if cs['pen_mm'] > 1.0: INVALID.append(f"penetration {cs['pen_mm']:.2f} mm at t={D.time:.3f} s ({seg})")
    return cs

# =============================================================================================== start states
def build_start():
    """returns (state, arm target 43, finger command 43) and sets the rack placement"""
    global RACK_SHIFT
    if args.start == 'legacy':
        RACKT_ = {k: v['rack_translation_mm'] for k, v in json.load(open('retreat_first.json')).items()}
        RACK_SHIFT = np.array(RACKT_[str(int(args.b))], float) * 1e-3
        set_rack_t(RACK_SHIFT)
        mj.mj_setState(M, D, np.load('drop_scn2_state.npy'), SPEC); mj.mj_forward(M, D)
        st = dict(mode='legacy', base=np.array(base_pin, float), base_q=np.array(base_q, float), c0=np.array(c0, float),
                  hold=np.array(snapq, float), ff=np.array(LAST_FF, float))
        arm_tgt = np.array(TGT, float).copy(); fcmd = np.zeros(43); fcmd[FI] = np.array(LAST_CMD, float)[FI]
        EVENTS.append(dict(what='legacy start (drop-release state, old bench)', rack_shift_mm=RACK_SHIFT.round(4).tolist()))
        return st, arm_tgt, fcmd
    z = np.load(os.path.join(FIX, args.route_row), allow_pickle=True)
    row = np.asarray(z['path'][args.row], float)
    PEL = np.asarray(pelvis(-0.40, 0.0, 0.775, 20.0), float)
    assert np.allclose(PEL, np.asarray(z['base'], float), atol=1e-6), 'route base differs from stance B'
    assert np.allclose(row[7:9], WAIST_REL[:2], atol=1e-9), 'route waist differs from stance B'
    arm_row = row[:7].copy()
    mj.mj_setState(M, D, np.load('drop_scn2_state.npy'), SPEC); mj.mj_forward(M, D)
    fing = np.array(D.qpos[FIN_Q], float).copy()             # closed grip posture (same state as the old bench)
    INH_settled = np.linalg.inv(wrist_T(D)) @ part_T(D)      # the in-hand relation the settled grip really has (old bench)
    D.qpos[:7] = PEL; D.qpos[19:22] = WAIST_REL; D.qpos[ARM_Q] = arm_row; D.qpos[FIN_Q] = fing
    D.qvel[:] = 0; mj.mj_forward(M, D)
    INH_used = INH_settled if args.inh == 'settled' else INH
    set_part_T(D, wrist_T(D) @ INH_used); mj.mj_forward(M, D)
    EVENTS.append(dict(what='in-hand relation used at the route start', inh=args.inh,
                       planner_minus_used_mm=np.round((INH[:3, 3] - INH_used[:3, 3]) * 1e3, 3).tolist(),
                       rot_deg=round(float(np.degrees(np.linalg.norm(Rot.from_matrix(INH[:3, :3].T @ INH_used[:3, :3]).as_rotvec()))), 3)))
    cl0 = min_clear_part_shelf()
    RACK_SHIFT = np.array([0.0, 0.0, (cl0 - args.b) * 1e-3])
    set_rack_t(RACK_SHIFT); mj.mj_forward(M, D)
    st = dict(mode='route', base=PEL.copy(), base_q=PEL.copy(), c0=None, hold=np.array(D.qpos, float), ff=np.array(LAST_FF, float), kin=(args.route_hold == 'kinematic'))
    arm_tgt = np.array(D.qpos[QA], float); arm_tgt[RA] = arm_row
    fcmd = np.zeros(43); fcmd[FI] = np.array(LAST_CMD, float)[FI]     # stored grip command (squeeze), as the legacy start
    EVENTS.append(dict(what='route start placed', shelf_clear_before_shift_mm=round(float(cl0), 4), rack_shift_mm=RACK_SHIFT.round(4).tolist(),
                       arm_release_row=np.round(arm_row, 5).tolist(), fingers_closed=np.round(fing, 5).tolist(),
                       arm_joint_margin_rad=round(float(np.min(np.minimum(arm_row - LO_ARM, HI_ARM - arm_row))), 4),
                       wrist_yaw_margin_rad=round(float(min(arm_row[6] - LO_ARM[6], HI_ARM[6] - arm_row[6])), 4)))
    return st, arm_tgt, fcmd

# =============================================================================================== opening
def open_cmd(order, t, cmd0):
    """finger command (43 array, finger entries FI) at time t for a registered order; open posture TGT_OPEN"""
    c = cmd0.copy()
    def lin(i, t0, t1, tgt):
        j = int(FI[i]); f = min(max((t - t0) / (t1 - t0), 0.0), 1.0)
        c[j] = cmd0[j] + (tgt - cmd0[j]) * f
    if order == 'D':
        lin(0, 0.0, 0.15, TGT_OPEN[0]); lin(1, 0.15, 0.30, TGT_OPEN[1]); lin(2, 0.15, 0.30, TGT_OPEN[2])
        for i in (3, 4, 5, 6): lin(i, 0.0, 0.30, POST_F[i])
    elif order == 'A':
        for i in (0, 1, 2): lin(i, 0.0, 1 / 3, TGT_OPEN[i])
        for i in (5, 6): lin(i, 1 / 3, 2 / 3, POST_F[i])
        for i in (3, 4): lin(i, 2 / 3, 1.0, POST_F[i])
    elif order == 'B':
        for i in (3, 4, 5, 6): lin(i, 0.0, 0.5, POST_F[i])
        for i in (0, 1, 2): lin(i, 0.5, 1.0, TGT_OPEN[i])
    elif order == 'C':
        for i in (0, 1, 2): lin(i, 0.0, 1.0, TGT_OPEN[i])
        for i in (3, 4, 5, 6): lin(i, 0.0, 1.0, POST_F[i])
    return c

def gate_check(gl, HNC, t):
    hr = hand_rack_mm(); hp = hand_part_mm(HNC); ab = arm_body_mm()
    gl['hand_rack_min_mm'] = min(gl['hand_rack_min_mm'], hr); gl['hand_part_nc_min_mm'] = min(gl['hand_part_nc_min_mm'], hp)
    gl['arm_body_min_mm'] = min(gl['arm_body_min_mm'], ab)
    if gl['first_fail'] is None:
        if hr < HR_PRIMARY: gl['first_fail'] = dict(gate='hand_rack_5mm', t=round(t, 3), mm=round(hr, 3))
        elif hp < HP_GATE: gl['first_fail'] = dict(gate='hand_part_3mm', t=round(t, 3), mm=round(hp, 3))
        elif ab < AB_GATE: gl['first_fail'] = dict(gate='arm_body_5mm', t=round(t, 3), mm=round(ab, 3))

# =============================================================================================== exit planning
def fib_dirs(n):
    i = np.arange(n) + 0.5; phi = np.arccos(1 - 2 * i / n); th = np.pi * (1 + 5 ** 0.5) * i
    return np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]

def plan_path(q_start, part_plan, base_qpos, d, axis, ang_deg, step=STEP, L_max=L_MAX):
    """walks the wrist pivot along d (unit vector, mm per step) with a rotation of ang_deg about axis over L_max.
    Rows: IK (joint-limit aware), joint margin, singularity, arm-body, hand-rack, hand-part. The scene is the planned
    hand pose with open fingers and the part at part_plan. Hard failures stop the path; 5 mm and 3 mm rules are labelled."""
    global D
    PD.qpos[:] = base_qpos; PD.qvel[:] = 0; PD.qpos[ARM_Q] = q_start; mj.mj_kinematics(M, PD)
    T0 = np.eye(4); T0[:3, 3] = PD.xpos[WRIST_BODY]; T0[:3, :3] = PD.xmat[WRIST_BODY].reshape(3, 3)
    R0 = T0[:3, :3]; p0 = T0[:3, 3]
    rows = []; q = np.array(q_start, float); hard = None; soft5 = None; hp_start = None
    saved = D; D = PD
    try:
        s = 0.0
        while s <= L_max + 1e-9:
            R = (Rot.from_rotvec(np.asarray(axis, float) * np.radians(ang_deg) * (s / L_max)).as_matrix() @ R0) if ang_deg else R0
            Tt = np.eye(4); Tt[:3, :3] = R; Tt[:3, 3] = p0 + np.asarray(d, float) * s * 1e-3
            r = ik_limit(q, Tt, base_qpos); q = r['q']
            PD.qpos[:] = base_qpos; PD.qvel[:] = 0; PD.qpos[ARM_Q] = q; PD.qpos[FIN_Q] = TGT_OPEN
            set_part_T(PD, part_plan); mj.mj_kinematics(M, PD)
            hr = hand_rack_mm(); hp = hand_part_mm(HAND_G); ab = arm_body_mm()
            if hp_start is None: hp_start = hp
            rows.append(dict(s=round(s, 3), q=np.round(q, 6).tolist(), pos_err_mm=round(r['pos_err_mm'], 4), rot_err_deg=round(r['rot_err_deg'], 4),
                             sv_min=round(r['sv_min'], 5), joint_margin=round(r['joint_margin'], 5), clipped=r['clipped'],
                             hand_rack_mm=round(hr, 3), hand_part_mm=round(hp, 3), arm_body_mm=round(ab, 3)))
            g = None
            if r['pos_err_mm'] > 0.5 or r['rot_err_deg'] > 0.5: g = 'ik_residual'
            elif r['joint_margin'] < JMARGIN - 1e-6: g = 'joint_margin'
            elif r['sv_min'] < SV_MIN: g = 'singularity'
            elif ab < AB_GATE: g = 'arm_body_5mm'
            elif s >= 10.0 and hp < HP_GATE: g = 'hand_part_3mm'
            elif s < 10.0 and hp < min(hp_start, HP_GATE) - 0.05: g = 'hand_part_early'
            elif hr < HR_FALLBACK: g = 'hand_rack_3mm'
            if g is not None:
                hard = dict(gate=g, s_mm=round(s, 3)); break
            if hr < HR_PRIMARY and soft5 is None: soft5 = dict(gate='hand_rack_5mm (fallback only)', s_mm=round(s, 3))
            if hr >= HR_OUT: break
            s += step
    finally:
        D = saved
    reached = bool(rows) and rows[-1]['hand_rack_mm'] >= HR_OUT and hard is None
    primary = reached and soft5 is None
    return dict(rows=rows, hard=hard, soft5=soft5, reached=reached, primary=primary, fallback=reached and not primary,
                length_mm=rows[-1]['s'] if rows else 0.0,
                min_hand_part_after10=min([r['hand_part_mm'] for r in rows if r['s'] >= 10.0] or [0.0]),
                min_hand_rack=min([r['hand_rack_mm'] for r in rows] or [0.0]),
                min_arm_body=min([r['arm_body_mm'] for r in rows] or [0.0]),
                min_joint_margin=min([r['joint_margin'] for r in rows] or [0.0]))

def score_of(p):
    return min(p['min_hand_part_after10'], p['min_hand_rack']) if p['reached'] else None

def search_exits(q_start, part_plan, base_qpos, label):
    dirs = fib_dirs(200); table = []
    for k, d in enumerate(dirs):
        p = plan_path(q_start, part_plan, base_qpos, d, [1, 0, 0], 0.0)
        table.append(dict(k=k, d=np.round(d, 6).tolist(), axis=[1, 0, 0], ang=0.0, reached=p['reached'], primary=p['primary'],
                          fallback=p['fallback'], hard=p['hard'], score=score_of(p), length_mm=p['length_mm'], min_hr=round(p['min_hand_rack'], 3),
                          min_hp=round(p['min_hand_part_after10'], 3), min_jm=round(p['min_joint_margin'], 4)))
    ranked = sorted([t for t in table if t['reached']], key=lambda t: (-(t['score'] or 0), t['length_mm']))
    rot_rows = []
    for t in ranked[:10]:
        for ax, ang in (([1, 0, 0], 5.0), ([1, 0, 0], -5.0), ([0, 1, 0], 5.0), ([0, 1, 0], -5.0), ([0, 0, 1], 5.0), ([0, 0, 1], -5.0)):
            p = plan_path(q_start, part_plan, base_qpos, t['d'], ax, ang)
            rot_rows.append(dict(k=t['k'], d=t['d'], axis=ax, ang=ang, reached=p['reached'], primary=p['primary'], fallback=p['fallback'],
                                 hard=p['hard'], score=score_of(p), length_mm=p['length_mm'], min_hr=round(p['min_hand_rack'], 3),
                                 min_hp=round(p['min_hand_part_after10'], 3), min_jm=round(p['min_joint_margin'], 4)))
    best0 = sorted([t for t in table + rot_rows if t['reached']], key=lambda t: (-(t['score'] or 0), t['length_mm']))
    ring_rows = []
    if best0:
        b0 = best0[0]; d0 = np.array(b0['d'], float)
        e1 = np.cross(d0, [0.0, 0.0, 1.0]); e1 = e1 / np.linalg.norm(e1); e2 = np.cross(d0, e1)
        for a in (-3.0, 0.0, 3.0):
            for bb in (-3.0, 0.0, 3.0):
                if a == 0 and bb == 0: continue
                dv = d0 + np.tan(np.radians(a)) * e1 + np.tan(np.radians(bb)) * e2; dv = dv / np.linalg.norm(dv)
                p = plan_path(q_start, part_plan, base_qpos, dv, b0['axis'], b0['ang'])
                ring_rows.append(dict(d=np.round(dv, 6).tolist(), axis=b0['axis'], ang=b0['ang'], reached=p['reached'], primary=p['primary'],
                                      fallback=p['fallback'], hard=p['hard'], score=score_of(p), length_mm=p['length_mm'],
                                      min_hr=round(p['min_hand_rack'], 3), min_hp=round(p['min_hand_part_after10'], 3), min_jm=round(p['min_joint_margin'], 4)))
    allrows = table + rot_rows + ring_rows
    cands = sorted([t for t in allrows if t['reached']], key=lambda t: (-(t['score'] or 0), t['length_mm']))
    best2 = []
    for t in cands:
        if all(not (np.allclose(t['d'], u['d']) and t['ang'] == u['ang'] and t['axis'] == u['axis']) for u in best2):
            best2.append(t)
        if len(best2) == 2: break
    fails = {}
    for t in table:
        if t['hard']: fails[t['hard']['gate']] = fails.get(t['hard']['gate'], 0) + 1
    return dict(label=label, n_directions=len(dirs), n_reached_straight=sum(t['reached'] for t in table),
                n_primary_straight=sum(t['primary'] for t in table), n_reached_rot=sum(t['reached'] for t in rot_rows),
                n_reached_ring=sum(t['reached'] for t in ring_rows), straight_hard_fail_counts=fails,
                best_two=best2, ring_center=best0[0] if best0 else None, table=table, rot_rows=rot_rows, ring_rows=ring_rows,
                joint_limits_lo=np.round(LO_ARM, 5).tolist(), joint_limits_hi=np.round(HI_ARM, 5).tolist(), margin_rad=JMARGIN, sv_min=SV_MIN)

# =============================================================================================== exit execution
def run_exit_planned(spec, st, stt, arm_tgt, fcmd_open):
    d = np.array(spec['dir'], float); axis = spec['axis']; ang = float(spec['ang']); L = float(spec['length_mm'])
    if spec.get('plan') == 'nominal':
        pl = json.load(open(spec['plan_file'])); part_plan = np.array(pl['part_T'], float)
    else:
        part_plan = part_T(D).copy()       # ORACLE (labelled)
    Pd_base = np.array(D.qpos, float)
    p = plan_path(np.array(D.qpos[ARM_Q], float), part_plan, Pd_base, d, axis, ang)
    if not p['reached'] or abs(p['length_mm'] - L) > 1e-6:
        return dict(failed='planned exit not realised', plan_hard=p['hard'], plan_length_mm=p['length_mm'], plan_reached=p['reached'])
    rows = p['rows']; ss = np.array([r['s'] for r in rows]); qs = np.array([r['q'] for r in rows])
    T_exit = L / 50.0; n_exit = int(round(T_exit / 1e-3))
    T_start_exit = part_T(D).copy(); W0 = wrist_T(D).copy()
    hf = rk = kt = 0.0; peak = 0.0; wrist_err = []; tr = []
    for k in range(n_exit):
        s = min((k + 1) / n_exit * L, L)
        q_t = np.array([np.interp(s, ss, qs[:, j]) for j in range(7)])
        tgt = np.array(D.qpos[QA], float); tgt[RA] = q_t
        ctrl_step(D, tgt, fcmd_open, st)
        peak = max(peak, float(np.abs(D.qvel[DOF[RA]]).max()))
        cs = log_row('exit', extra=dict(s_mm=round(s, 3)))
        hf = max(hf, cs['hand']); rk = max(rk, cs['rack']); kt = max(kt, cs['kit'])
        if (k + 1) % 10 == 0:
            wT = wrist_T(D); tgt_p = W0[:3, 3] + d * s * 1e-3
            e = float(np.linalg.norm(wT[:3, 3] - tgt_p) * 1e3); wrist_err.append(e); tr.append(round(e, 3))
    Tn = part_T(D)
    return dict(dir=spec['dir'], axis=axis, ang_deg=ang, length_mm=L, exit_time_s=round(T_exit, 3), plan=spec.get('plan'),
                plan_min_joint_margin_rad=round(p['min_joint_margin'], 4), plan_min_hand_rack_mm=round(p['min_hand_rack'], 3),
                plan_min_hand_part_after10_mm=round(p['min_hand_part_after10'], 3), plan_min_arm_body_mm=round(p['min_arm_body'], 3),
                plan_primary=p['primary'], plan_fallback=p['fallback'], track_err_max_mm=round(max(wrist_err) if wrist_err else 0.0, 3),
                peak_arm_joint_speed=round(peak, 3), exit_hand_force_max_N=round(hf, 4), exit_rack_force_max_N=round(rk, 4),
                exit_kit_force_max_N=round(kt, 4), exit_part_disp_mm=round(float(np.linalg.norm(Tn[:3, 3] - T_start_exit[:3, 3])) * 1e3, 3),
                exit_part_rot_deg=round(tilt_deg(Tn, T_start_exit), 3),
                criterion_force_le_1N=bool(hf <= 1.0), criterion_disp_le_5mm=bool(np.linalg.norm(Tn[:3, 3] - T_start_exit[:3, 3]) * 1e3 <= 5.0),
                criterion_rot_le_2deg=bool(tilt_deg(Tn, T_start_exit) <= 2.0), failed=None)

def run_exit_legacy(st, stt, arm_tgt, fcmd_open):
    """old opening_exit_sim2 exit, reproduced for the nominal legacy run only: direction [-0.846, 0.136, 0.515], 5 deg about X
    over 200 mm, online IK with 3 iterations and NO joint limits (defect 1), 30 mm rule, 50 mm/s."""
    D_EXIT = np.array([-0.846, 0.136, 0.515]); AX = np.array([1.0, 0, 0]); ANG = 5.0
    exit_start_part = part_T(D).copy(); exit_start_T = wrist_T(D).copy()
    pW0 = exit_start_T[:3, 3].copy(); R0 = exit_start_T[:3, :3].copy()
    def pose_at(s_mm):
        R = Rot.from_rotvec(AX * np.radians(ANG) * (s_mm / 200.0)).as_matrix()
        Tt = np.eye(4); Tt[:3, :3] = R @ R0; Tt[:3, 3] = pW0 + D_EXIT * s_mm * 1e-3
        return Tt
    bp_, bm_, pW_ = hand_base()
    L_exit = None
    for s in np.arange(0, 201, 2.0):
        T = np.eye(4); T[:3, :3] = Rot.from_rotvec(AX * np.radians(ANG) * (s / 200.0)).as_matrix(); T[:3, 3] = D_EXIT * s * 1e-3
        set_hand(T, bp_, bm_, pW_)
        crk, _ = clearance(OBS_RK, cut=0.035)
        if crk * 1e3 >= 30.0: L_exit = s; break
    set_hand(np.eye(4), bp_, bm_, pW_)
    T_exit_s = max(L_exit / 50.0, 0.5); n_exit = int(round(T_exit_s / 1e-3))
    peak = 0.0; wrist_err = 0.0; hf = rk = kt = 0.0
    for k in range(n_exit):
        s = min((k + 1) / n_exit * L_exit, L_exit)
        q = ik_arm(D.qpos[QA].copy(), pose_at(s), iters=3)
        tgt = D.qpos[QA].copy(); tgt[RA] = q[RA]
        ctrl_step(D, tgt, fcmd_open, st)
        peak = max(peak, float(np.abs(D.qvel[DOF[RA]]).max()))
        wrist_err = max(wrist_err, float(np.linalg.norm(wrist_T(D)[:3, 3] - pose_at(s)[:3, 3])) * 1e3)
        cs = log_row('exit'); hf = max(hf, cs['hand']); rk = max(rk, cs['rack']); kt = max(kt, cs['kit'])
    Tn = part_T(D)
    return dict(legacy=True, length_mm=L_exit, exit_time_s=round(T_exit_s, 3), peak_arm_joint_speed=round(peak, 3),
                wrist_track_err_max_mm=round(wrist_err, 3), exit_hand_force_max_N=round(hf, 4), exit_rack_force_max_N=round(rk, 4),
                exit_kit_force_max_N=round(kt, 4), exit_part_disp_mm=round(float(np.linalg.norm(Tn[:3, 3] - exit_start_part[:3, 3])) * 1e3, 3),
                exit_part_rot_deg=round(tilt_deg(Tn, exit_start_part), 3), failed=None)

def placement_eval(hist, final_T, hand_contacts_end, warnings):
    W = []
    for g in sorted(g for g in PARTG if cm_all[g]):
        da = M.geom_dataid[g]
        if da < 0: continue
        va, nv = M.mesh_vertadr[da], M.mesh_vertnum[da]
        W.append(M.mesh_vert[va:va + nv] @ D.geom_xmat[g].reshape(3, 3).T + D.geom_xpos[g])
    W = np.vstack(W); verts = (W - final_T[:3, 3]) @ final_T[:3, :3]
    slots = {}
    for k_, v in SLOTS0.items():
        vv = dict(v); vv['pos'] = [v['pos'][0] + RACK_SHIFT[0], v['pos'][1] + RACK_SHIFT[1], v['pos'][2] + RACK_SHIFT[2]]
        vv['floor_m'] = v['floor_m'] + RACK_SHIFT[2]; slots[k_] = vv
    P = np.array(hist); times = np.linspace(0.0, 0.5, len(P))
    sc = PE_SCORE(verts, times, P, slots['D01'], list(slots.values()), robot_touching=(hand_contacts_end > 0), warnings=warnings)
    return {k: (v if isinstance(v, (int, float, str, bool, type(None))) else str(v)) for k, v in sc.items()} | dict(
        evaluator_only=True, note='placement evaluator (trimstack/place_eval) on the final 0.5 s; not a retreat or hold criterion')

# =============================================================================================== flow
def perturb(st, arm_tgt):
    info = {}
    Tw = wrist_T(D); INH_now = np.linalg.inv(Tw) @ part_T(D)
    if args.draw >= 0:
        dr = json.load(open(os.path.join(HERE, 'release_bench_draws.json')))['draws'][args.draw]
        Rd = Rot.from_rotvec(np.radians(np.array(dr['rot_deg']))).as_matrix()
        Tt = np.eye(4); Tt[:3, :3] = Rd @ Tw[:3, :3]; Tt[:3, 3] = Tw[:3, 3] + np.array(dr['pos_mm']) * 1e-3
        r = ik_limit(D.qpos[ARM_Q].copy(), Tt, np.array(D.qpos, float))
        D.qpos[ARM_Q] = r['q']; arm_tgt[RA] = r['q']; D.qvel[:] = 0; mj.mj_forward(M, D)
        set_part_T(D, wrist_T(D) @ INH_now); mj.mj_forward(M, D)
        info = dict(kind='draw', draw=args.draw, seed=dr['seed'], pos_mm=dr['pos_mm'], rot_deg=dr['rot_deg'],
                    ik_pos_err_mm=round(r['pos_err_mm'], 4), ik_rot_err_deg=round(r['rot_err_deg'], 4), ik_joint_margin=round(r['joint_margin'], 4))
        if r['pos_err_mm'] > 0.5 or r['rot_err_deg'] > 0.5: info['invalid'] = 'draw release pose not reached within limits'
    if args.offset:
        dy, dz, dyaw, dpitch = [float(x) for x in args.offset.split(',')]
        Toff = np.eye(4); Toff[:3, :3] = Rot.from_euler('zy', [np.radians(dyaw), np.radians(dpitch)]).as_matrix()
        Toff[:3, 3] = [0.0, dy * 1e-3, dz * 1e-3]
        set_part_T(D, Tw @ Toff @ INH_now); mj.mj_forward(M, D)
        info.update(kind='offset_hand_frame', dy_mm=dy, dz_mm=dz, dyaw_deg=dyaw, dpitch_deg=dpitch)
        cs = contact_summary(D); info['start_pen_mm'] = round(cs['pen_mm'], 4)
        if cs['pen_mm'] > 1.0: info['invalid'] = f"start penetration {cs['pen_mm']:.2f} mm"
    return info

def finish(summary):
    summary['masks_hash_before'] = MASK0; summary['masks_hash_after'] = masks_hash()
    summary['impratio'] = float(M.opt.impratio)
    summary['warnings_mujoco'] = int(sum(int(D.warning[i].number) for i in range(len(D.warning))))
    summary['invalid_reasons'] = list(INVALID)
    summary['wall_s'] = round(time.time() - T_WALL0, 1)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    json.dump(summary, open(args.out, 'w'), indent=1, default=str)
    json.dump(dict(log=RAW_LOG, events=EVENTS), open(os.path.join(args.raw, args.tag + '_log.json'), 'w'), default=str)
    short = {k: v for k, v in summary.items() if k not in ('search',)}
    print(json.dumps(short, default=str)[:3000], flush=True)

def main():
    summary = dict(tag=args.tag, stage=args.stage, start=args.start, b=args.b, order=args.order, order_label=ORDER_LABEL[args.order],
                   ik=args.ik, draw=args.draw, offset=args.offset, control=args.control, route_row=args.row,
                   bench_label='BENCH ONLY: fixed-base test instrument, says nothing about balance',
                   truth_entries=['simulator start state after the settle (start control)', 'oracle plan (only --plan oracle:*)',
                                  'realised part motion (report only)', 'placement evaluator'])
    if args.stage == 'search':
        return stage_search(summary)
    st, arm_tgt, fcmd_closed = build_start()
    if args.stage == 'diag':
        return stage_diag(summary, st, arm_tgt, fcmd_closed)
    info = perturb(st, arm_tgt) if (args.draw >= 0 or args.offset) else {}
    if info: summary['perturbation'] = info
    if info.get('invalid'):
        summary['status'] = 'INVALID'; INVALID.append(info['invalid']); return finish(summary)
    INH_before = np.linalg.inv(wrist_T(D)) @ part_T(D)
    cs0 = contact_summary(D)
    for _ in range(1000):                             # 1.0 s settle (registered)
        ctrl_step(D, arm_tgt, fcmd_closed, st)
    INH_after = np.linalg.inv(wrist_T(D)) @ part_T(D)
    slip = float(np.linalg.norm(INH_after[:3, 3] - INH_before[:3, 3]) * 1e3)
    cs1 = contact_summary(D)
    start_ok = bool(slip < 2.0 and cs1['thumb'] and cs1['fingers'] >= 1)
    summary['start_control'] = dict(ok=start_ok, slip_mm=round(slip, 4), thumb_contact=cs1['thumb'], finger_contacts=cs1['fingers'],
                                    pen_at_start_mm=round(cs0['pen_mm'], 4))
    if not start_ok:
        summary['status'] = 'NOT STARTED'; return finish(summary)
    if INVALID:
        summary['status'] = 'INVALID'; return finish(summary)
    STT['pre_open'] = part_T(D).copy()
    if args.start == 'legacy':
        arm_tgt[RA] = np.array(D.qpos[QA], float)[RA]     # old bench: the arm holds its post-settle posture during the opening
    S0 = set()
    for c in range(D.ncon):
        con = D.contact[c]; g1, g2 = int(con.geom1), int(con.geom2)
        if (g1 in PART_SET) != (g2 in PART_SET):
            o = g2 if g1 in PART_SET else g1
            if o in HAND_SET: S0.add(o)
    HAND_NC = np.array([g for g in HAND_G if g not in S0], int)
    summary['contact_start_hand_geoms'] = sorted(int(g) for g in S0)
    if args.control == 'no_shelf':
        M.geom_contype[SHELF_G] = 0; M.geom_conaffinity[SHELF_G] = 0; mj.mj_forward(M, D)
    gl = dict(hand_rack_min_mm=1e9, hand_part_nc_min_mm=1e9, arm_body_min_mm=1e9, first_fail=None)
    fcmd = fcmd_closed.copy()
    if args.control != 'no_open':
        n_open = int(round(OPEN_DUR / 1e-3))
        for k in range(n_open):
            fcmd = open_cmd(args.order, (k + 1) * 1e-3, fcmd_closed)
            ctrl_step(D, arm_tgt, fcmd, st); log_row('open')
            if (k + 1) % 10 == 0: gate_check(gl, HAND_NC, D.time)
    fcmd_open = open_cmd(args.order, OPEN_DUR, fcmd_closed) if args.control != 'no_open' else fcmd_closed.copy()
    T_end_open = part_T(D).copy()
    summary['opening'] = dict(order=args.order, duration_s=OPEN_DUR, control=args.control,
                              part_disp_mm_at_open_end=round(float(np.linalg.norm(T_end_open[:3, 3] - STT['pre_open'][:3, 3])) * 1e3, 3),
                              tilt_deg_at_open_end=round(tilt_deg(T_end_open, STT['pre_open']), 3), gates=gl)
    if INVALID:
        summary['status'] = 'INVALID'; return finish(summary)
    if args.stage == 'rest':
        for _ in range(500): ctrl_step(D, arm_tgt, fcmd_open, st); log_row('rest_hold')
        T = part_T(D)
        pose = dict(part_T=T.tolist(), pre_open_T=STT['pre_open'].tolist(), disp_mm=round(float(np.linalg.norm(T[:3, 3] - STT['pre_open'][:3, 3])) * 1e3, 3),
                    tilt_deg=round(tilt_deg(T, STT['pre_open']), 3))
        json.dump(pose, open(os.path.join(args.raw, args.tag + '_rest_pose.json'), 'w'))
        summary['rest'] = dict(disp_mm=pose['disp_mm'], tilt_deg=pose['tilt_deg'], rest_pose_file=os.path.join(args.raw, args.tag + '_rest_pose.json'))
        summary['status'] = 'REST DONE'; return finish(summary)
    ex = run_exit_legacy(st, STT, arm_tgt, fcmd_open) if args.ik == 'legacy' else run_exit_planned(json.load(open(args.exit_spec)), st, STT, arm_tgt, fcmd_open)
    summary['exit'] = ex
    hist = []; hand_end_count = 0
    end_tgt = np.array(D.qpos[QA], float)
    for _ in range(500):
        ctrl_step(D, end_tgt, fcmd_open, st); cs = log_row('final_hold')
        T = part_T(D); q = Rot.from_matrix(T[:3, :3]).as_quat()
        hist.append(np.r_[T[:3, 3], q[3], q[0], q[1], q[2]])
    cs_end = contact_summary(D)
    summary['final'] = dict(part_T=part_T(D).tolist(), hand_contacts_end=cs_end['n_hand_contacts'],
                            disp_vs_pre_open_mm=round(float(np.linalg.norm(part_T(D)[:3, 3] - STT['pre_open'][:3, 3])) * 1e3, 3),
                            tilt_vs_pre_open_deg=round(tilt_deg(part_T(D), STT['pre_open']), 3), hand_rack_mm=round(hand_rack_mm(), 3))
    summary['placement'] = placement_eval(hist, part_T(D), cs_end['n_hand_contacts'], warnings=int(sum(int(D.warning[i].number) for i in range(len(D.warning)))))
    if INVALID: summary['status'] = 'INVALID'
    elif ex.get('failed'): summary['status'] = 'EXIT FAILED'
    else: summary['status'] = 'DONE'
    finish(summary)

def stage_diag(summary, st, arm_tgt, fcmd):
    """all contacts at the start (distance, normal force), then 100 ms: wrist, part, first non-grip contact on the part (diagnostic)"""
    mj.mj_forward(M, D)
    fr = np.zeros(6); cons = []
    for c in range(D.ncon):
        con = D.contact[c]; g1, g2 = int(con.geom1), int(con.geom2)
        mj.mj_contactForce(M, D, c, fr)
        cons.append(dict(g1=M.geom(g1).name or str(g1), b1=M.body(M.geom_bodyid[g1]).name, g2=M.geom(g2).name or str(g2),
                         b2=M.body(M.geom_bodyid[g2]).name, dist_mm=round(float(con.dist) * 1e3, 3), fn_N=round(float(fr[0]), 3)))
    summary['start_contacts'] = cons
    W0 = wrist_T(D).copy(); T0 = part_T(D).copy()
    rows = []; first_nongrip = None
    for k in range(100):
        ctrl_step(D, arm_tgt, fcmd, st)
        Wk = wrist_T(D); Tk = part_T(D)
        for c in range(D.ncon):
            con = D.contact[c]; g1, g2 = int(con.geom1), int(con.geom2)
            if (g1 in PART_SET) != (g2 in PART_SET):
                o = g2 if g1 in PART_SET else g1
                if o not in HAND_SET and first_nongrip is None:
                    first_nongrip = dict(ms=k + 1, geom=M.geom(o).name or str(o), body=M.body(M.geom_bodyid[o]).name)
        if (k + 1) % 10 == 0:
            rows.append(dict(ms=k + 1, wrist_disp_mm=round(float(np.linalg.norm(Wk[:3, 3] - W0[:3, 3])) * 1e3, 3),
                             part_disp_mm=round(float(np.linalg.norm(Tk[:3, 3] - T0[:3, 3])) * 1e3, 3),
                             waist_yaw_dev_rad=round(float(D.qpos[19] - st['hold'][19]), 5),
                             waist_roll_dev_rad=round(float(D.qpos[20] - st['hold'][20]), 5), part_z_mm=round(float(Tk[2, 3]) * 1e3, 3)))
    summary['diag_rows'] = rows
    summary['first_nongrip_contact'] = first_nongrip
    summary['status'] = 'DIAG DONE'
    finish(summary)

def stage_search(summary):
    st, arm_tgt, fcmd_closed = build_start()
    spec = args.plan or ''
    if spec.startswith('nominal:'):
        pl = json.load(open(spec.split(':', 1)[1])); part_plan = np.array(pl['part_T'], float); label = 'nominal rest pose (policy side)'
        q_start = np.array(arm_tgt[RA], float)
    elif spec.startswith('oracle:'):
        mj.mj_setState(M, D, np.load(spec.split(':', 1)[1]), SPEC); mj.mj_forward(M, D)
        part_plan = part_T(D).copy(); label = 'ORACLE true end state (truth, labelled)'
        q_start = np.array(D.qpos[ARM_Q], float)
    else:
        raise SystemExit('--plan nominal:<json> or oracle:<npy> required')
    base_qpos = np.array(D.qpos, float)
    res = search_exits(q_start, part_plan, base_qpos, label)
    summary['search'] = {k: v for k, v in res.items() if k not in ('table', 'rot_rows', 'ring_rows')}
    summary['search_rows_file'] = os.path.join(args.raw, args.tag + '_search_rows.json')
    json.dump(dict(table=res['table'], rot_rows=res['rot_rows'], ring_rows=res['ring_rows']), open(summary['search_rows_file'], 'w'))
    summary['status'] = 'SEARCH DONE'
    finish(summary)

if __name__ == '__main__':
    main()
