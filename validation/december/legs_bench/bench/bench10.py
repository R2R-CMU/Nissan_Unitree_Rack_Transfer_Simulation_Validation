# NOT REVIEWED YET. Diagnostic bench, simulation only. Some bench inputs are simulator truth (attitude, pelvis, part and
# contacts): evaluation and bench setup only, not a design of the robot's control. Local paths are environment variables (see --help).
# BENCH v10 (lead), DIAGNOSTIC: bench9d with the decisions taken by the modules of trimstack: ContactGuard (approach and withdrawal),
# ReleasePhases (lowering, confirm, raise, opening, withdrawal entry and arm command from the plan) and ContactReaction (hold, back off 30 mm
# along the path at half speed, retry while contacts <= 2, retreat). Truth (contacts, poses) is evaluation only. Inputs: the path file, the
# lowering and withdrawal files, the open posture, the start state (BENCH_RUN, BENCH_T0). Not yet run: the identity check and the start check
# need an approved simulation run.
# INSERTION, LOWERING, RELEASE AND WITHDRAWAL ON THE LEGS, BENCH v9 (lead), DIAGNOSTIC. As bench8 (placed start, path planned with the TRUE start
# pose, noise-free attitude), then: lower the part on the shelf, detect the contact from the ARM TORQUES, fade the part weight out of leg and arm
# feedforward (w 0 -> 1 in 0.5 s), open the hand to the library open posture (0.5 s), withdraw, stand. If the shelf contact is not detected before
# the lowering hold ends, the hand stays closed (FAILED). Robot-side signals only for the decisions; contacts and poses are evaluation.
# version d: BENCH_RACK_SHIFT=dx_mm,dy_mm,yaw_deg moves the destination rack against the plan (= error of the measured robot pose): turned about the pelvis, then shifted; everything else as version c
# version c (review 2026-12-23): threshold default 0.2 N, load must be confirmed after the fade (drop > 0.66 N) before the hand opens, robot-rack contact checked every step, pass needs true shelf contact at detection and opening and part height change < 3 mm after opening
# version b: the withdrawal file starts with the opening (hand rises 5.7 mm while it opens), detection threshold BENCH_DET_N (N)
# usage: bench9d.py CODE_DIR PATH.npz OUT.npz ATT_WEIGHT REACT(0/1) T_PATH0 LOWER.npz WITHDRAW.npz OPEN.json   env as bench8; BENCH_TSTOP ends early,
# BENCH_W0=1 keeps w at 0 and the hand closed (identity test against bench8)
import sys, time, os, json
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
USAGE = """Usage: python -B bench10.py CODE_DIR PATH.npz OUT.npz ATT_WEIGHT REACT(0/1) T_PATH0 LOWER.npz WITHDRAW.npz OPEN.json
Environment: TRIM_ROOT (folder with g1_free.xml), BENCH_RUN, BENCH_T0, BENCH_MODULES (trimstack folder of the release code:
contact_guard and release_phases), BENCH_GUARD_OFF (0/1), BENCH_GUARD_PATH, BENCH_FORCE_ALARM_AT, BENCH_NO_RELEASE,
BENCH_DET_N, BENCH_RACK_SHIFT, BENCH_V0, BENCH_BLEND_S, BENCH_TSTOP, ARMHOLD_KI. CODE_DIR must contain trimstack/.
Outputs an npz with the run records and a PASS / NOT PASSED line."""
if len(sys.argv) < 10 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no run (give the arguments shown above)' if len(sys.argv) < 10 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)

CODE, path_file, out, att, react = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), sys.argv[5] == '1'
T_P0 = float(sys.argv[6]) if len(sys.argv) > 6 else 2.0; LOW_F, WD_F, OPEN_F = sys.argv[7:10]; W0 = os.environ.get('BENCH_W0') == '1'; T_STAND = 3.0; T_DET = 1.6; T_OPEN = 0.8
sys.path.insert(0, CODE)
from trimstack import armhold_law as AL, standlqr as LQ
assert os.path.abspath(AL.__file__).startswith(os.path.abspath(CODE) + os.sep)
ROOT = need('TRIM_ROOT'); RUN = need('BENCH_RUN'); T0 = float(need('BENCH_T0')); AWAY = os.environ.get('BENCH_AWAY') == '1'; G = 9.81
m = mj.MjModel.from_xml_path(ROOT + '/g1_free.xml'); m.opt.impratio = 50; d = mj.MjData(m)
z = np.load(RUN + '/trajectory.npz', allow_pickle=True); q0 = np.asarray(z['qpos'])[int(np.argmin(abs(np.asarray(z['time']) - T0)))].copy()
HELD = 'part_S15'; OFF = np.array([50.0, 50.0, 0.0])
for b in range(1, m.nbody if AWAY else 1):
    n = m.body(b).name
    if m.body_parentid[b] == 0 and m.body_dofnum[b] == 0 and 'cart' in n: m.body_pos[b] += OFF
    elif m.body_parentid[b] == 0 and m.body_dofnum[b] == 6 and n.startswith('part') and n != HELD: a = m.jnt_qposadr[m.body_jntadr[b]]; q0[a:a + 3] += OFF
RS = [float(x) for x in os.environ.get('BENCH_RACK_SHIFT', '0,0,0').split(',')]; tc = m.body('target_cart').id; assert m.body_parentid[tc] == 0 and m.body_dofnum[tc] == 0
if any(RS):
    ry = Rot.from_euler('z', RS[2], degrees=True); piv = np.r_[q0[:2], 0.0]; m.body_pos[tc] = ry.apply(m.body_pos[tc] - piv) + piv + np.array([RS[0], RS[1], 0.0]) / 1e3; qc = (ry * Rot.from_quat(m.body_quat[tc][[1, 2, 3, 0]])).as_quat(); m.body_quat[tc] = qc[[3, 0, 1, 2]]
    print('destination rack moved: %s mm, %s deg about the pelvis; new origin %s' % (RS[:2], RS[2], np.round(m.body_pos[tc], 5).tolist()))
d.qpos[:] = q0; mj.mj_forward(m, d)
P = np.load(path_file); pt, pq, pn = np.asarray(P['t'], float), np.asarray(P['q'], float), [str(n) for n in P['joint_names']]

pt = pt - pt[0]; T_INS = float(pt[-1]); LW, WD = np.load(LOW_F), np.load(WD_F)
def seg(Z, t0):                                                        # columns in the order of the insertion path
    nn = [str(n) for n in Z['joint_names']]; return t0 + np.asarray(Z['t'], float) - float(Z['t'][0]), np.asarray(Z['q'], float)[:, [nn.index(n) for n in pn]]
T_L0 = T_INS + 0.5; lt, lq = seg(LW, T_L0); T_L1 = float(lt[-1]); T_O0 = T_L1 + T_DET; T_W0 = T_O0 + float(WD['open_s']) + float(WD['hold_s']); wt, wq = seg(WD, T_O0)   # the withdrawal file begins with the opening (the hand rises while it opens)
wt = wt + 1e-3; DET = float(os.environ.get('BENCH_DET_N', '0.2')); T_W1 = float(wt[-1])
J1 = float(np.abs(lq[0] - pq[-1]).max()); J2 = float(np.abs(wq[0] - lq[-1]).max())
if os.environ.get('BENCH_NO_RELEASE') != '1': assert J1 < 2e-3 and J2 < 2e-3, ('segments do not join', J1, J2)   # G0/G1 end before the lowering: the join is not used
pt = np.r_[pt, lt, T_O0, wt]; pq = np.vstack([pq, lq, lq[-1:], wq]); assert (np.diff(pt) > 0).all()
OPEN = json.load(open(OPEN_F)); T_END = T_P0 + pt[-1] + T_STAND; T_STOP = float(os.environ.get('BENCH_TSTOP', T_END)); print('segments (path time): insertion end %.2f lowering %.2f..%.2f opening %.2f withdrawal %.2f..%.2f, joins %.1e %.1e rad' % (T_INS, T_L0, T_L1, T_O0, T_W0, T_W1, J1, J2), flush=True)
wrist = m.body('right_wrist_yaw_link').id; part = m.body(HELD).id; mp = float(m.body_mass[part])
SH = (np.asarray(P['base_target_pos'], float) - np.asarray(P['base_arrival_pos'], float)) if os.environ.get('BENCH_SHIFT') == '1' else np.zeros(3); T_SH = float(P['pelvis_move_s']) if SH.any() else 1.0
def ref_xyz(tt): u = min(max((tt - T_P0) / T_SH, 0.0), 1.0); return q0[:3] + (3 * u * u - 2 * u ** 3) * SH
_R = d.xmat[wrist].reshape(3, 3); com_w = _R.T @ (d.xipos[part] - d.xpos[wrist])
t1 = time.time(); table, table0 = [AL.build_arm_table(m, q0, pt, pq, pn, T_P0, T_END, wrist, kg_, att_weight=att, react=react, part_com=com_w, pel_shift=SH, shift_t=(T_P0, T_SH), ki_att=float(os.environ.get('ARMHOLD_KI', '0'))) for kg_ in (mp, 0.0)]; print('body shift mm', np.round(1e3 * SH, 1).tolist(), 'over', T_SH, 's; path base minus start state mm', np.round(1e3 * (np.asarray(P['base_arrival_pos'] if 'base_arrival_pos' in P.files else (P['base_ref_pos'][0] if 'base_ref_pos' in P.files else q0[:3] * np.nan)) - q0[:3]), 2).tolist()); print('table build %.1f s, part %.3f kg' % (time.time() - t1, mp), flush=True)
law = AL.ArmTableLaw(m, table, wrist, mp); law0 = AL.ArmTableLaw(m, table0, wrist, 0.0)
legd = np.array([m.joint(n).dofadr[0] for n in LQ.LEG_NAMES]); legf = np.array([m.jnt_actfrcrange[m.joint(n).id][1] for n in LQ.LEG_NAMES])
ACT = [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] == 3 and m.joint(i).name not in LQ.LEG_NAMES]
hq = np.array([m.joint(n).qposadr[0] for n in ACT]); hv = np.array([m.joint(n).dofadr[0] for n in ACT]); hand = np.array(['hand' in n for n in ACT])
def _gain(n):                                                          # gains of trimstack/motion.py (waist, shoulder and elbow); hand as in the older bench
    if 'hand' in n: return 5.0, 0.5
    if 'waist' in n: return 600.0, 25.0
    if 'shoulder' in n or 'elbow' in n: return 255.0, 9.0
    return 120.0, 2.5
kp, kd = np.array([_gain(n) for n in ACT]).T
bus = np.load(RUN + '/bus.npz', allow_pickle=True); tr = np.asarray(bus['ctrl'][int(round(T0 / float(bus['dt'])))], float)
aj = [m.joint(m.actuator_trnid[i][0]).name for i in range(m.nu)]; tau_rec = np.array([tr[aj.index(n)] for n in ACT]); u_prev = np.array([tr[aj.index(n)] for n in LQ.LEG_NAMES])
def part_comp():                                                       # joint torques that carry the held part (applied at its centre of mass)
    jp = np.zeros((3, m.nv)); mj.mj_jac(m, d, jp, None, d.xipos[part], wrist); return (jp.T @ np.array([0, 0, mp * G]))[hv]
off = (tau_rec - d.qfrc_bias[hv] - np.where(hand, 0.0, part_comp())) / kp; base = q0[hq].copy(); col = {ACT.index(n): j for j, n in enumerate(pn)}
print('start offsets mrad (arm, waist)', {ACT[a].replace('_joint', ''): round(1e3 * float(off[a]), 1) for a in col}, 'path row0 - state mrad %.2f' % (1e3 * max(abs(pq[0, j] - base[a]) for a, j in col.items())), flush=True)
def target(tt):
    s = min(max(tt - T_P0, 0.0), pt[-1] - pt[0]) + pt[0]; q = base.copy(); v = np.zeros(len(ACT)); mov = pt[0] < s < pt[-1]
    for a, j in col.items():
        q[a] = np.interp(s, pt, pq[:, j]); v[a] = (np.interp(min(s + .005, pt[-1]), pt, pq[:, j]) - np.interp(max(s - .005, pt[0]), pt, pq[:, j])) / .01 if mov else 0.0
    return q, v
hi = {a: float(OPEN[n]) for a, n in enumerate(ACT) if n in OPEN}; assert len(hi) == 7, len(hi)
CART_ = {b for b in range(1, m.nbody) if 'cart' in m.body(m.body_rootid[b]).name}; ROB_ = {b for b in range(m.nbody) if m.body_rootid[b] == m.body('pelvis').id}; CONFIRM_N = 0.66; isC = np.array([b in CART_ for b in range(m.nbody)]); isR = np.array([b in ROB_ for b in range(m.nbody)]); rr_ticks = 0; rr_first = None
rel = dict(confirm=np.nan, w=0.0, t_det=None, t_open=None, F0=None, buf=[], low=0.0, failed=False)
arm8 = [ACT.index(n) for n in pn]
def f_est(tau_hv):                                                     # vertical force of the hand on the part (N): applied arm torques minus arm gravity (model, measured angles), least squares on the vertical Jacobian at the planned COM
    jp = np.zeros((3, m.nv)); mj.mj_jac(m, d, jp, None, d.xpos[wrist] + d.xmat[wrist].reshape(3, 3) @ com_w, wrist); j = jp[2, hv[arm8]]; return float(j @ (tau_hv[arm8] - d.qfrc_bias[hv][arm8]) / (j @ j))
DIG = {b: next(k for k in ('thumb', 'middle', 'index', 'palm') if k in m.body(b).name) for b in range(m.nbody) if m.body(b).name.startswith('right_hand') and any(k in m.body(b).name for k in ('thumb', 'middle', 'index', 'palm'))}
PNAME = lambda tp: 'insert' if tp < T_L0 else 'lower' if tp < T_L1 else 'detect' if tp < T_O0 else 'open' if tp < T_W0 else 'withdraw' if tp < T_W1 else 'stand'
feet = [m.body(n).id for n in LQ.FOOT_BODIES]; Rf = [Rot.from_matrix(d.xmat[b].reshape(3, 3)) for b in feet]
CART = {b for b in range(1, m.nbody) if 'cart' in m.body(m.body_rootid[b]).name}; PAIRS = {}
ROB = {b for b in range(m.nbody) if m.body_rootid[b] == m.body('pelvis').id}
hull = [LQ.hull_halfplanes(LQ.contact_points_xy(m, d, [n])) for n in LQ.FOOT_BODIES]; o0 = [d.xpos[b][:2].copy() for b in feet]
Rw0 = Rot.from_matrix(d.xmat[wrist].reshape(3, 3)); pw0 = Rw0.inv().apply(d.xpos[part] - d.xpos[wrist]); Rp0 = Rw0.inv() * Rot.from_matrix(d.xmat[part].reshape(3, 3))
[l_.start(0.0, d.qpos[7:50].copy(), d.qpos[3:7].copy(), u_prev=u_prev, blend_s=float(os.environ.get('BENCH_BLEND_S', '1.5'))) for l_ in (law, law0)]
if os.environ.get('BENCH_V0') == '1':                                   # start velocities from the recording (as bench12)
    i_ = int(np.argmin(abs(np.asarray(z['time']) - T0))); v_ = np.zeros(m.nv); mj.mj_differentiatePos(m, v_, float(z['time'][i_ + 1] - z['time'][i_ - 1]), z['qpos'][i_ - 1], z['qpos'][i_ + 1]); d.qvel[:] = v_
print('blend_s', os.environ.get('BENCH_BLEND_S', '1.5'), 'start velocities', os.environ.get('BENCH_V0', '0'), flush=True)

# the modules come from the committed release worktree (BENCH_MODULES, its trimstack directory), under the alias trimstack_rel,
# so that the frozen CODE directory (armhold law) stays the only trimstack on the path
import importlib, importlib.util
MOD_DIR = need('BENCH_MODULES')
_spec = importlib.util.spec_from_file_location('trimstack_rel', os.path.join(MOD_DIR, '__init__.py'), submodule_search_locations=[MOD_DIR])
_pkg = importlib.util.module_from_spec(_spec); sys.modules['trimstack_rel'] = _pkg; _spec.loader.exec_module(_pkg)
CG = importlib.import_module('trimstack_rel.contact_guard'); RPH = importlib.import_module('trimstack_rel.release_phases')
print('modules from', MOD_DIR, 'commit ' + os.environ.get('BENCH_MODULE_COMMIT', 'unset'), 'guard off' if os.environ.get('BENCH_GUARD_OFF') == '1' else 'guard on', flush=True)
NOISE_N = float(os.environ.get('BENCH_NOISE_N', '0.016'))          # measured standstill sd (bench9c)
GUARD_PATH = float(os.environ.get('BENCH_GUARD_PATH', '0.0'))       # path time the guard activates (approach)
gkp = np.array([_gain(n)[0] for n in pn]); gkd = np.array([_gain(n)[1] for n in pn])
guard = CG.ContactGuard(m, kp=gkp, kd=gkd, joints=tuple(pn))
rx = CG.ContactReaction(); ph = None; wcur = 0.0; arm_cmd = None; shift = 0.0; hold_q = None; back = None; retreat = None
gprev = None; gact_on = False; tp_alarm = 0.0; tb_path = 0.0; rr_ticks = 0; rr_first = None; log = []
pr1_hist = []
GUARD_OFF = os.environ.get('BENCH_GUARD_OFF') == '1'                     # isolation check: the guard runs nothing
g_prev = None; frozen = False; t_hold3 = None; t_alarm = None; frz_t0 = 0.0; ovr_t0 = None; ovr_v = None; last_tv = np.zeros(len(arm8))
FORCE_AT = float(os.environ.get('BENCH_FORCE_ALARM_AT', 'nan'))     # G0 only: artificial alarm at this simulated time (free space)
WD_OPEN = float(WD['open_s']); WD_HOLD = float(WD['hold_s']); wt_rel = np.asarray(WD['t'], float) - float(WD['t'][0])
assert abs(float(np.median(np.diff(np.asarray(LW['t'], float)))) - float(np.median(np.diff(wt_rel)))) < 1e-9, 'lowering and withdrawal files must share one time step'
plan_dict = dict(q_lower=lq, dt_plan=float(np.median(np.diff(np.asarray(LW['t'], float)))),
                 q_open=wq[wt_rel < WD_OPEN - 1e-9], q_out=wq[wt_rel >= WD_OPEN + WD_HOLD - 1e-9])
assert len(plan_dict['q_open']) > 0 and len(plan_dict['q_out']) > 0
def path_at(tpath):                                                   # insertion path in pn order at path time tpath (s)
    return np.array([np.interp(tpath, pt, pq[:, j]) for j in range(len(pn))])

def smoothstep_(u):
    u = min(max(float(u), 0.0), 1.0); return u * u * (3 - 2 * u)
GUARD_JOINT_NAMES = pn
wq_from = None
def back_target(tp_alarm, dist=0.03):
    """Insertion path pose one 30 mm wrist step before the alarm pose (along the path), and the path time it takes (s)."""
    w0 = wrist_of(path_at(tp_alarm)); tb = tp_alarm
    while tb > pt[0] and np.linalg.norm(wrist_of(path_at(tb)) - w0) < dist: tb -= 0.005
    return path_at(tb), tb
def wrist_of(q8):
    dq = mj.MjData(m); dq.qpos[:] = d.qpos
    dq.qpos[hq[arm8]] = q8
    mj.mj_kinematics(m, dq); return dq.xpos[wrist].copy()

R0 = Rot.from_quat(q0[[4, 5, 6, 3]]); rec = {k: [] for k in 't pel_err_mm att_err_deg edge_mm cop_world fz tilt_deg tau slip_mm slip_deg arm_err_mrad other_contacts robot_rack_N part_rack_N foot_move_mm part_other part_pos part_quat qpos w_rel f_est hand_part_N shelf_N tau_hand q_hand'.split()}; tw = time.time(); N = int(round(T_END / .001))
for k in range(N + 1):
    tt = k * .001
    if k % 10 == 0:
        fz = [0., 0.]; cp = np.zeros((2, 2)); oc = 0; hp = dict(thumb=0., middle=0., index=0., palm=0.); rr = pr = 0.0; po = 0
        for i in range(d.ncon):
            c = d.contact[i]; b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            if (b1 in CART or b2 in CART) and ({b1, b2} & ROB or part in (b1, b2)):
                fr = np.zeros(6); mj.mj_contactForce(m, d, i, fr); f_ = float(np.linalg.norm(fr[:3]))
                if part in (b1, b2): pr += f_; PAIRS[('part', m.geom(c.geom1).name or m.geom(c.geom2).name)] = max(PAIRS.get(('part', m.geom(c.geom1).name or m.geom(c.geom2).name), 0.0), f_)
                else: rr += f_ + 1e-9; rb = b1 if b1 in ROB else b2; PAIRS[('robot', m.body(rb).name)] = max(PAIRS.get(('robot', m.body(rb).name), 0.0), f_)
            if part in (b1, b2) and any(m.body(b).name.startswith('right_') for b in (b1, b2)):
                fr = np.zeros(6); mj.mj_contactForce(m, d, i, fr); ob = b1 if b2 == part else b2; hp[DIG.get(ob, 'palm')] += float(np.linalg.norm(fr[:3]))
            if part in (b1, b2) and not ({b1, b2} & CART) and not any(m.body(b).name.startswith('right_hand') for b in (b1, b2)): po += 1
            if not ({b1, b2} & ROB): continue
            if 0 in (b1, b2) and (b1 in feet or b2 in feet):
                f = feet.index(b1 if b1 in feet else b2); fr = np.zeros(6); mj.mj_contactForce(m, d, i, fr); fz[f] += fr[0]; cp[f] += fr[0] * c.pos[:2]
            elif not (part in (b1, b2)): oc += 1                       # robot against itself, floor (not feet) or anything else
        cp = np.array([cp[f] / max(fz[f], 1e-9) for f in (0, 1)]); ed = []
        for f in (0, 1): n_, dd_, _ = hull[f]; ed.append(1e3 * float(np.min(-(n_ @ cp[f] + dd_) / np.hypot(n_[:, 0], n_[:, 1]))))   # feet planted: hull of the start
        Rw = Rot.from_matrix(d.xmat[wrist].reshape(3, 3)); pw = Rw.inv().apply(d.xpos[part] - d.xpos[wrist]); Rp = Rw.inv() * Rot.from_matrix(d.xmat[part].reshape(3, 3)); tq, _ = target(tt)
        for kk, v in dict(t=tt, pel_err_mm=1e3 * (d.qpos[:3] - ref_xyz(tt)), att_err_deg=np.degrees((R0.inv() * Rot.from_quat(d.qpos[[4, 5, 6, 3]])).as_rotvec()), edge_mm=ed, cop_world=cp, fz=fz,
                          foot_move_mm=[1e3 * float(np.linalg.norm(d.xpos[b][:2] - o0[f])) for f, b in enumerate(feet)], part_other=po, tilt_deg=[np.degrees((Rf[f].inv() * Rot.from_matrix(d.xmat[b].reshape(3, 3))).magnitude()) for f, b in enumerate(feet)], tau=law_tau if k else u_prev, slip_mm=1e3 * np.linalg.norm(pw - pw0),
                          slip_deg=np.degrees((Rp0.inv() * Rp).magnitude()), arm_err_mrad=1e3 * (d.qpos[hq] - (tq_full if 'tq_full' in globals() else tq))[list(col)], other_contacts=oc, robot_rack_N=rr, part_rack_N=pr, part_pos=d.xpos[part].copy(), part_quat=d.xquat[part].copy(), qpos=d.qpos.copy(), w_rel=rel['w'], f_est=rel.get('F', np.nan), hand_part_N=[hp[x_] for x_ in ('thumb', 'middle', 'index', 'palm')], shelf_N=pr, tau_hand=tau_hv[hand] if k else tau_rec[hand], q_hand=d.qpos[hq][hand]).items(): rec[kk].append(v)
        if d.qpos[2] < q0[2] - .15: print('FALL at %.2f' % tt); break
        if not np.all(np.isfinite(d.qpos)): print('NOT FINITE at %.2f' % tt); break
    if k == N or tt >= T_STOP - 1e-9: break
    if os.environ.get('BENCH_NO_RELEASE') == '1' and (tt - T_P0 - shift) >= T_INS:
        print('FAILED: no release in this run; insertion end reached at %.3f s (path %.3f), run stops here' % (tt, T_INS), flush=True); rel['failed'] = True; break
    tp = tt - shift - T_P0                                              # path clock: frozen while the reaction holds or backs off
    tc_now = tt - shift                                                 # path clock: the table time (frozen in hold/back-off, reversed in the back-off)
    st_ = (tt, d.qpos[7:50].copy(), d.qvel[6:49].copy(), d.qpos[3:7].copy(), d.qvel[3:6].copy()); uA = law.step(*st_, t_ref=tc_now); uB = law0.step(*st_, t_ref=tc_now)
    law_tau = np.clip(uA if wcur == 0.0 else (1 - wcur) * uA + wcur * uB, -legf, legf)
    tq_full, tv_full = target(tt - shift); tq_full = tq_full.copy(); tv_full = tv_full.copy()
    if retreat is not None:
        s_ = smoothstep_((tt - retreat['t0']) / retreat['dur']); qt = (1 - s_) * retreat['from'] + s_ * retreat['to']; tv_full[arm8] = 0.0; tq_full[arm8] = qt
    elif back is not None:
        s_ = smoothstep_((tt - back['t0']) / back['dur']); qt = (1 - s_) * back['from'] + s_ * back['to']; tv_full[arm8] = 0.0; tq_full[arm8] = qt
    elif hold_q is not None:
        tq_full[arm8] = hold_q; tv_full[arm8] = 0.0
    elif arm_cmd is not None:
        tq_full[arm8] = arm_cmd; tv_full[arm8] = 0.0
    ovr_now = (retreat is not None) or (back is not None) or (hold_q is not None) or (arm_cmd is not None)
    if ovr_now:                                                         # overridden target: the last path velocity ramps to 0 over 0.05 s (no jump)
        if ovr_t0 is None: ovr_t0 = tt; ovr_v = last_tv.copy()
        tv_full[arm8] = ovr_v * max(0.0, 1.0 - (tt - ovr_t0) / 0.05)
    else:
        ovr_t0 = None
        tc_k = tt - shift                                               # path velocity: derivative of the linear path over 1 ms (no 10 ms staircase)
        last_tv = (path_at(tc_k - T_P0) - path_at(tc_k - 0.001 - T_P0)) / 0.001     # path time = clock - T_P0
        tv_full[arm8] = last_tv
    tg = tq_full + off
    if rel['t_open'] is not None:                                      # opening: from the closed torque targets to the library open posture, by joint name
        u = min(max((tt - rel['t_open']) / 0.5, 0.0), 1.0); u = u * u * (3 - 2 * u)
        for a_, q_ in hi.items(): tg[a_] = (1 - u) * tg[a_] + u * q_
    tau_hv = d.qfrc_bias[hv] + np.where(hand, 0.0, (1 - wcur) * part_comp()) + kp * (tg - d.qpos[hq]) + kd * (tv_full - d.qvel[hv])
    rel['w'] = wcur
    if k % 5 == 0 and tp > T_L0 - 0.5:                                 # 200 Hz: robot-side shelf estimate, phases tick every 5 ms
        f = f_est(tau_hv); rel['buf'].append((tp, f)); rel['F'] = float(np.mean([x_ for _, x_ in rel['buf'][-10:]]))
        if ph is None and tp >= T_L0:
            base_ = [x_ for tp_, x_ in rel['buf'] if T_L0 - 0.3 <= tp_ < T_L0]
            rel['F0'] = float(np.mean(base_))
            ph = RPH.ReleasePhases(t_lowering_end=T_P0 + T_L1, baseline_samples=base_, dt=0.005, withdraw_s=T_W1 - T_W0,
                                   noise_N=NOISE_N, plan=plan_dict)
            print('phases start at %.3f s (baseline %.2f N from %d samples)' % (tt, rel['F0'], len(base_)), flush=True)
        if ph is not None and ph.phase not in ('done', 'failed', 'stopped_in_opening', 'not_confirmed'):
            fo = rel['t_open'] is not None and tt - rel['t_open'] >= 0.5
            wok = bool(np.abs(d.qpos[hq[arm8]] - tq_full[arm8]).max() < 0.02)
            st = ph.tick(tt - shift, f, fingers_open=fo, withdraw_ok=(wok if ph.phase == 'withdrawal' else None))
            wcur, arm_cmd = st['w'], st['arm_q']
            if st['trigger'] is not None and rel['t_det'] is None:
                rel['t_det'] = st['trigger']; print('shelf contact detected at %.3f s (path %.3f, %s): estimate %.2f N, true part-rack %.2f N' % (st['trigger'], st['trigger'] - T_P0, PNAME(st['trigger'] - T_P0), f, pr), flush=True)
            if st['phase'] == 'opening' and rel['t_open'] is None:
                rel['t_open'] = tt; rel['confirm'] = ph.det.drop(); print('confirmed: drop %.2f N, opening at %.3f s' % (rel['confirm'], tt), flush=True)
            if st['phase'] in ('failed', 'stopped_in_opening', 'not_confirmed'):
                rel['failed'] = True; print('PHASE %s: %s' % (st['phase'], st['failure']), flush=True); log.append(st['phase'])
                break
    # ---- guard: approach (before lowering) and withdrawal
    gon = (not GUARD_OFF) and ((tp >= max(GUARD_PATH, 0.0) and tp < T_L0) or (ph is not None and ph.phase == 'withdrawal')) and not frozen   # never before the path start (start-up transient)
    if gon and not gact_on: guard.activate(tt); gact_on = True
    if not gon and gact_on: guard.deactivate(); gact_on = False
    if k % 10 == 0:                                                    # 100 Hz samples: causal backward differences over 10 ms (as the validated recordings)
        qv10 = np.zeros(m.nv)
        if g_prev is not None: mj.mj_differentiatePos(m, qv10, 0.01, g_prev['q'], d.qpos)     # velocity over the last 10 ms
        tgt10 = tg[arm8].copy()
        if g_prev is not None and gact_on:
            qacc10 = (qv10 - g_prev['qv']) / 0.01
            tv10 = tv_full[arm8].copy()                                          # the applied target velocity (plan or ramp), as the law uses it
            tau_cmd = gkp * (tgt10 - d.qpos[hq[arm8]]) + gkd * (tv10 - qv10[hv[arm8]])      # the full commanded PD torque, start offset included
            gs = guard.step(tt, d.qpos, qv10, qacc10, tau_cmd)
            if (gs['alarm'] or (np.isfinite(FORCE_AT) and tt >= FORCE_AT)) and not frozen:
                hold_q = tq_full[arm8].copy(); tp_alarm = tp; log.append('alarm %.3f (%s)' % (tt, gs['reason']))
                tgt_, tb_path = back_target(tp_alarm)
                back = dict(t0=tt, dur=max((tp_alarm - tb_path) / 0.5, 0.05), **{'from': hold_q.copy(), 'to': tgt_})
                frozen = True; frz_t0 = tt; guard.deactivate(); gact_on = False; t_alarm = tt
                print('GUARD alarm at %.3f s (norm %s N, reason %s): back off 30 mm, path %.3f -> %.3f' % (tt, None if gs['norm'] is None else round(gs['norm'], 2), gs['reason'], tp_alarm, tb_path), flush=True)
        g_prev = dict(q=d.qpos.copy(), qv=qv10, tg=tgt10)
    if frozen and back is not None and tt - back['t0'] >= back['dur'] and t_hold3 is None:
        t_hold3 = tt                                                      # back-off done: hold the back-off pose 3 s, then FAILED
    if t_hold3 is not None and tt - t_hold3 >= 3.0:
        print('FAILED: contact in front of the slot at %.3f s (alarm %.3f s); no retry; part not placed' % (tt, t_alarm), flush=True); rel['failed'] = True; break
    if frozen:
        shift += 0.001                                                 # path clock frozen during the back-off and the hold
    pr1 = 0.0
    for i_c in range(d.ncon):
        c_ = d.contact[i_c]; b1_, b2_ = int(m.geom_bodyid[c_.geom1]), int(m.geom_bodyid[c_.geom2])
        if part in (b1_, b2_) and ((b1_ in CART) or (b2_ in CART)) and not ({b1_, b2_} & ROB):
            fr_ = np.zeros(6); mj.mj_contactForce(m, d, i_c, fr_); pr1 += float(np.linalg.norm(fr_[:3]))
    if pr1 > 0.0: pr1_hist.append((tt, pr1))
    d.qfrc_applied[:] = 0                                              # as bench9d: torques are set fresh every step
    d.qfrc_applied[legd] = law_tau; d.qfrc_applied[hv] += tau_hv; mj.mj_step(m, d)
    if d.ncon:                                                         # every step: any robot-rack contact
        a_, b_ = m.geom_bodyid[d.contact.geom1], m.geom_bodyid[d.contact.geom2]
        if bool(((isC[a_] & isR[b_]) | (isC[b_] & isR[a_])).any()): rr_ticks += 1; rr_first = rr_first or tt

o = {k: np.asarray(v) for k, v in rec.items()}; o.update(ki_att=np.array(law.ki_att), arm_cols=np.array([ACT[a] for a in col]), t_path0=np.array(T_P0), path_end=np.array(T_P0 + pt[-1] - pt[0]), att_weight=np.array(att), react=np.array(react), wall_s=np.array(time.time() - tw), t_det=np.array(rel['t_det'] or np.nan), t_open=np.array(rel['t_open'] or np.nan), F0=np.array(rel['F0'] or np.nan), confirm_N=np.array(rel['confirm']), robot_rack_steps=np.array(rr_ticks), rack_shift=np.array(RS), pelvis0=q0[:3].copy(), T_seg=np.array([T_L0, T_L1, T_O0, T_W0, T_W1]) + T_P0, hand_names=np.array([n for n in ACT if 'hand' in n])); np.savez(out, **o)
e = np.linalg.norm(o['pel_err_mm'], axis=1); a = np.linalg.norm(o['att_err_deg'], axis=1); ok = o['edge_mm'].min() >= 10 and e.max() <= 3 and a.max() <= .5 and tt >= T_END - .01 and not rel['failed']
BO = o['t'] < (rel['t_open'] or 1e9); held = o['slip_mm'][BO].max() < 25 and o['part_other'].max() == 0; released = rel['t_open'] is not None and bool((o['hand_part_N'][-50:] == 0).all()); held = held and released; planted = o['foot_move_mm'].max() < 3 and o['fz'].min() > 50; ok = ok and held and planted and o['other_contacts'].max() == 0 and o['robot_rack_N'].max() == 0 and o['part_rack_N'].max() <= 20
at = lambda x: int(np.argmin(np.abs(o['t'] - x)))
if rel['t_open'] is not None:
    zc = o['part_pos'][at(rel['t_open']):, 2]; z0 = float(zc[0]); dz = 1e3 * float(np.abs(zc - z0).max()); sh = (float(o['shelf_N'][at(rel['t_det'])]), float(o['shelf_N'][at(rel['t_open'])])); ok = ok and min(sh) > 0 and dz < 3
    print('true shelf force at detection %.2f N, at opening %.2f N | part centre height change after opening %.2f mm' % (*sh, dz))
ok = ok and rr_ticks == 0; print('robot-rack contact steps %d, first %s' % (rr_ticks, rr_first))
print('PASS (place_eval separately)' if ok else 'NOT PASSED', '| released %s, detection %s, slip before opening %.2f mm |' % (released, rel['t_det'], o['slip_mm'][BO].max()), '| part held and released %s, feet planted %s (move max %.2f mm, load min %.0f N), part-other %d, slip max %.2f mm |' % (held, planted, o['foot_move_mm'].max(), o['fz'].min(), o['part_other'].max(), o['slip_mm'].max()), '| robot-rack max %.1f N (%d records) | part-rack max %.2f N first %s s | part end %s | pairs %s |' % (o['robot_rack_N'].max(), (o['robot_rack_N'] > 0).sum(), o['part_rack_N'].max(), round(float(o['t'][np.argmax(o['part_rack_N'] > 0)]), 2) if (o['part_rack_N'] > 0).any() else '-', np.round(o['part_pos'][-1], 4), {k: round(v, 2) for k, v in PAIRS.items()}), '| end %.2f of %.2f s | pressure point to sole edge min L %.1f R %.1f mm | pelvis max %.2f mm %.3f deg (t %.2f) | tilt max %.2f %.2f | slip end %.2f mm %.2f deg | arm error max %.1f mrad | other contacts %d | wall %.0f s' % (tt, T_END, *o['edge_mm'].min(0), e.max(), a.max(), o['t'][a.argmax()], *o['tilt_deg'].max(0), o['slip_mm'][-1], o['slip_deg'][-1], np.abs(o['arm_err_mrad']).max(), o['other_contacts'].max(), o['wall_s']))

# ---- G1 pass rule (evaluation only, truth): robot stands to the end, body limits as case 7, rack force below 5 N within
# 0.1 s after the alarm, part held, no robot-rack contact. The part not being placed is expected.
if t_alarm is not None:
    # G1 rule (truth, every 1 ms step): rack force below 5 N from alarm + 0.1 s to the end; a real touch near the alarm;
    # held (slip < 25 mm, no part-other contact up to alarm + 0.1 s); robot stands (pelvis height within 0.15 m of the start, no NaN)
    after_h = [f_ for t_, f_ in pr1_hist if t_ >= t_alarm + 0.1]
    g1_force = max(after_h) if after_h else 0.0
    near_h = [f_ for t_, f_ in pr1_hist if t_alarm - 0.1 < t_ <= t_alarm + 0.1]
    contact_near = bool(near_h and max(near_h) > 0.5)
    held_g1 = bool(o['slip_mm'][o['t'] <= t_alarm + 0.1].max() < 25 and o['part_other'].max() == 0)
    stands = bool(np.all(np.isfinite(o['qpos'])) and o['qpos'][-1][2] > q0[2] - .15)
    rack_ok = bool(g1_force < 5.0 and np.isfinite(g1_force))
    verdict = 'PASS' if (rack_ok and held_g1 and stands and rr_ticks == 0 and contact_near) else 'FAIL'
    print('G1 CHECK alarm %.3f s | contact within 0.1 s of the alarm: %s | rack force after alarm+0.1 s max %.2f N (need < 5) | held: %s | robot stands: %s | robot-rack contact steps %d | %s' % (
        t_alarm, contact_near, g1_force, held_g1, stands, rr_ticks, verdict), flush=True)

# ---- G0 checks (artificial alarm, free space): body attitude within 0.5 deg of its value before the alarm; no leg-torque step above 5 Nm per tick
if t_alarm is not None:
    att = np.linalg.norm(o['att_err_deg'], axis=1); pre = att[(o['t'] < t_alarm) & (o['t'] > t_alarm - 0.5)].mean() if ((o['t'] < t_alarm) & (o['t'] > t_alarm - 0.5)).any() else float('nan')
    after = att[(o['t'] >= t_alarm)]; dtau = np.abs(np.diff(o['tau'], axis=0)).max() if o['tau'].ndim == 2 else float('nan')
    stands0 = bool(np.all(np.isfinite(o['qpos'])) and o['qpos'][-1][2] > q0[2] - .15)     # height check (not NaN only)
    print('G0 CHECK alarm %.3f s | attitude max change after alarm %.3f deg (need < 0.5) | max leg-torque step per tick %.2f Nm (need < 5) | robot stands (height within 0.15 m, finite) %s' % (t_alarm, float(np.abs(after - pre).max()) if np.isfinite(pre) else float('nan'), dtau, stands0), flush=True)
