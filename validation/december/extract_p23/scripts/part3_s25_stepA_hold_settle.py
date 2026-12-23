# S25 SETTLE-ONLY COPY of the v4 bench (arm/waist posture hook for a new stand; the load-state refusal removed). S25 STEP A v4 (observer) COPY of bench13.py. Env: TRIM_ROOT, V4_CODE (folder holding the law package trimstack), V4_ON=1, V4_PULL0 (path time of the pull start), V4_TAU (default 0.15 s). Changes: HELD part_S25; BENCH_STANCE placement; path row 0 start; part mass 0 kg in the law; law's own first torque; arm start offsets 0; slip counted from hand closed; part-shelf force not a failure; N defined from T_END/BENCH_TSTOP (bench13 has it at line 60). BENCH v13 = v12 + BENCH_IMPRATIO (default 50, the official setting; other values are diagnostic, not valid for any gate)
# BENCH v12 = v8 + BENCH_BLEND_S (fade of the last torque, default 1.5), BENCH_TSTOP (end early), BENCH_V0=1 (start velocities from the recording), BENCH_TAU_T (time of the last applied torque)
# INSERTION ON THE LEGS, BENCH v8 (lead), DIAGNOSTIC: robot placed in the recorded state of a walk (BENCH_RUN, BENCH_T0), body held by the
# hold law alone (feet on the floor, nothing fixed), the right arm follows a planned path into the slot. Racks and all parts stay in place
# (BENCH_AWAY=1 moves them away: balance only). The path is planned with the TRUE start pose: placed start, no sensors in the loop, no release. Law inputs: joints, rates, IMU attitude (true quaternion, noise-free), gyro. Everything else is
# evaluation. usage: bench7.py CODE_DIR PATH.npz OUT.npz ATT_WEIGHT REACT(0/1) [T_PATH0=2.0] [T_AFTER=3.0]
import sys, time, os
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
if os.environ.get('BENCH_PHASES_JSON') and not os.environ.get('BENCH_PULL_MM'): raise SystemExit('refused: BENCH_PULL_MM required with BENCH_PHASES_JSON')  # checked before the run
CODE, path_file, out, att, react = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), sys.argv[5] == '1'
T_P0 = float(sys.argv[6]) if len(sys.argv) > 6 else 2.0; T_AFTER = float(sys.argv[7]) if len(sys.argv) > 7 else 3.0
sys.path.insert(0, CODE)
from trimstack import armhold_law as AL, standlqr as LQ
assert os.path.abspath(AL.__file__).startswith(os.path.abspath(CODE) + os.sep)
ROOT = os.environ['TRIM_ROOT']; RUN = os.environ['BENCH_RUN']; T0 = float(os.environ['BENCH_T0']); AWAY = os.environ.get('BENCH_AWAY') == '1'; G = 9.81
m = mj.MjModel.from_xml_path(ROOT + '/g1_free.xml'); m.opt.impratio = float(os.environ.get('BENCH_IMPRATIO', '50')); print('impratio', m.opt.impratio); d = mj.MjData(m)
z = np.load(RUN + '/trajectory.npz', allow_pickle=True); q0 = np.asarray(z['qpos'])[int(np.argmin(abs(np.asarray(z['time']) - T0)))].copy()
HELD = 'part_S25'; OFF = np.array([50.0, 50.0, 0.0])
for b in range(1, m.nbody if AWAY else 1):
    n = m.body(b).name
    if m.body_parentid[b] == 0 and m.body_dofnum[b] == 0 and 'cart' in n: m.body_pos[b] += OFF
    elif m.body_parentid[b] == 0 and m.body_dofnum[b] == 6 and n.startswith('part') and n != HELD: a = m.jnt_qposadr[m.body_jntadr[b]]; q0[a:a + 3] += OFF
# S25 step A: robot placed in the outer-grip stance; arms, waist and fingers start at the path's first row (path from part3_s25_stepA_path.py)
_ST = [float(v) for v in os.environ['BENCH_STANCE'].split(',')] if os.environ.get('BENCH_STANCE') else None
if _ST is not None:
    q0[0:3] = _ST[:3]; _qz = Rot.from_euler('z', np.radians(_ST[3])).as_quat(); q0[3:7] = [_qz[3], _qz[0], _qz[1], _qz[2]]
    _pz = np.load(path_file, allow_pickle=True)
    for _j, _nm in enumerate([str(x) for x in _pz['joint_names']]): q0[m.jnt_qposadr[m.joint(_nm).id]] = float(np.asarray(_pz['q'])[0, _j])
if os.environ.get('SETTLE_ARM_NPZ'):   # SETTLE copy: arm and waist posture for the new stand (same hand pose as the passed run's row 0)
    _A = np.load(os.environ['SETTLE_ARM_NPZ']); _pz = np.load(path_file, allow_pickle=True); _pn = [str(x) for x in _pz['joint_names']]
    for n, v in zip(_A['names'], _A['q']):   # the NPZ must equal the path's row 0 (checked, not overwritten; 23 Dec review)
        _j = _pn.index(str(n)); assert abs(float(v) - float(np.asarray(_pz['q'])[0, _j])) < 1e-9, ('settle arm NPZ differs from path row 0', str(n))
        q0[m.joint(str(n)).qposadr[0]] = float(v)
    for _j, _nm in enumerate(_pn): q0[m.jnt_qposadr[m.joint(_nm).id]] = float(np.asarray(_pz['q'])[0, _j])   # hand joints: path row 0
_LOADED_TAU = None
# SETTLE-ONLY copy: the load-state refusal is removed for the settling run that creates a settled state
if os.environ.get('BENCH_LOAD_STATE'):   # STEP A: settled start (qpos, qvel, law torque of the last row of a settling run)
    _S = np.load(os.environ['BENCH_LOAD_STATE']); q0 = np.asarray(_S['qpos'], float).copy(); _LOADED_TAU = np.asarray(_S['tau'], float).copy()
    d.qpos[:] = q0; d.qvel[:] = np.asarray(_S['qvel'], float); mj.mj_forward(m, d)
else:
    d.qpos[:] = q0; mj.mj_forward(m, d)
P = np.load(path_file); pt, pq, pn = np.asarray(P['t'], float), np.asarray(P['q'], float), [str(n) for n in P['joint_names']]
T_END = T_P0 + (pt[-1] - pt[0]) + T_AFTER; wrist = m.body('right_wrist_yaw_link').id; part = m.body(HELD).id; mp = 0.0   # STEP A: the shelf carries the part from start to end, so the law gets 0 kg (coordinator, 23 Dec)
SH = (np.asarray(P['base_target_pos'], float) - np.asarray(P['base_arrival_pos'], float)) if os.environ.get('BENCH_SHIFT') == '1' else np.zeros(3); T_SH = float(P['pelvis_move_s']) if SH.any() else 1.0
def ref_xyz(tt): u = min(max((tt - T_P0) / T_SH, 0.0), 1.0); return q0[:3] + (3 * u * u - 2 * u ** 3) * SH
_R = d.xmat[wrist].reshape(3, 3); com_w = _R.T @ (d.xipos[part] - d.xpos[wrist])
t1 = time.time(); _V3 = os.environ.get('STEP_V3') == '1'; assert not (_V3 and os.environ.get('V4_ON') == '1'), 'refused: STEP_V3 preset and V4 observer together'; _F = float(os.environ.get('V3_FORCE_N', '0.0'))
def _ramp(p):   # path time: on over 0.3 s from 2.2 s, off over 0.3 s from 4.2 s (the hand opens at 4.2 s)
    on, off = float(os.environ.get('V3_ON', '2.2')), float(os.environ.get('V3_OFF', '4.2'))   # defaults: short test; 90 mm run: on at pull start, off at open start
    return float(np.clip((p - on) / 0.3, 0.0, 1.0) * np.clip((off + 0.3 - p) / 0.3, 0.0, 1.0))
if _V3: print('V3 external hand force', _F, 'N along +x at', np.round(com_w, 4).tolist(), 'in wrist frame')
import sys as _s; _s.path.insert(0, os.environ['V4_CODE']) if os.environ.get('V4_ON') == '1' else None
if os.environ.get('V4_ON') == '1':
    from trimstack import pullest as PE, standlqr as _LQ
    _Dv = _LQ.Design(m, q0); _u0, _, _ = _LQ.feedforward_split(_Dv)
    _u1, _, _ = _LQ.feedforward_split(_Dv, ext=('right_wrist_yaw_link', np.zeros(3), (1.0, 0.0, 0.0)))
    DUF = _u1 - _u0                                         # leg torque change per 1 N of pull compensation (linearised at start pose)
    OBS = PE.PullObserver(m, tau_lp=float(os.environ.get('V4_TAU', '0.15')))
    V4_PULL0 = float(os.environ.get('V4_PULL0', '2.2'))    # path time of the pull start (path 2.2 short, 2.0 for 90 mm)
    print('V4 observer on, tau', float(os.environ.get('V4_TAU', '0.15')), 'pull start path', V4_PULL0)
    rec4 = {'r4': [], 'tau_applied': [], 'qfrc_applied_all': []}; PREV_APPLIED = [np.zeros(len(LQ.LEG_NAMES))]
table = AL.build_arm_table(m, q0, pt, pq, pn, T_P0, T_END, wrist, mp, att_weight=att, react=react, part_com=com_w, pel_shift=SH, shift_t=(T_P0, T_SH), ki_att=float(os.environ.get('ARMHOLD_KI', '0')), ext_body=('right_wrist_yaw_link' if _V3 else None), ext_local=tuple(com_w), ext_world=(_F, 0.0, 0.0), ext_ramp=(_ramp if _V3 else None)); print('body shift mm', np.round(1e3 * SH, 1).tolist(), 'over', T_SH, 's; path base minus start state mm', np.round(1e3 * (np.asarray(P['base_arrival_pos'] if 'base_arrival_pos' in P.files else (P['base_ref_pos'][0] if 'base_ref_pos' in P.files else q0[:3] * np.nan)) - q0[:3]), 2).tolist()); print('table build %.1f s, part %.3f kg' % (time.time() - t1, mp), flush=True)
law = AL.ArmTableLaw(m, table, wrist, mp)
legd = np.array([m.joint(n).dofadr[0] for n in LQ.LEG_NAMES]); legf = np.array([m.jnt_actfrcrange[m.joint(n).id][1] for n in LQ.LEG_NAMES])
ACT = [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] == 3 and m.joint(i).name not in LQ.LEG_NAMES]
hq = np.array([m.joint(n).qposadr[0] for n in ACT]); hv = np.array([m.joint(n).dofadr[0] for n in ACT]); hand = np.array(['hand' in n for n in ACT])
def _gain(n):                                                          # gains of trimstack/motion.py (waist, shoulder and elbow); hand as in the older bench
    if 'hand' in n: return 5.0, 0.5
    if 'waist' in n: return 600.0, 25.0
    if 'shoulder' in n or 'elbow' in n: return 255.0, 9.0
    return 120.0, 2.5
kp, kd = np.array([_gain(n) for n in ACT]).T
bus = np.load(RUN + '/bus.npz', allow_pickle=True); tr = np.asarray(bus['ctrl'][int(round(float(os.environ.get('BENCH_TAU_T', T0)) / float(bus['dt'])))], float)
aj = [m.joint(m.actuator_trnid[i][0]).name for i in range(m.nu)]; tau_rec = np.array([tr[aj.index(n)] for n in ACT]); u_prev = np.array([tr[aj.index(n)] for n in LQ.LEG_NAMES])
def part_comp():                                                       # joint torques that carry the held part (applied at its centre of mass)
    jp = np.zeros((3, m.nv)); mj.mj_jac(m, d, jp, None, d.xipos[part], wrist); return (jp.T @ np.array([0, 0, mp * G]))[hv]
# STEP A: arm start offsets zero (coordinator)
off = np.zeros_like((tau_rec - d.qfrc_bias[hv] - np.where(hand, 0.0, part_comp())) / kp); base = q0[hq].copy(); col = {ACT.index(n): j for j, n in enumerate(pn)}
print('start offsets mrad (arm, waist)', {ACT[a].replace('_joint', ''): round(1e3 * float(off[a]), 1) for a in col}, 'path row0 - state mrad %.2f' % (1e3 * max(abs(pq[0, j] - base[a]) for a, j in col.items())), flush=True)
def target(tt):
    s = min(max(tt - T_P0, 0.0), pt[-1] - pt[0]) + pt[0]; q = base.copy(); v = np.zeros(len(ACT)); mov = pt[0] < s < pt[-1]
    for a, j in col.items():
        q[a] = np.interp(s, pt, pq[:, j]); v[a] = (np.interp(min(s + .005, pt[-1]), pt, pq[:, j]) - np.interp(max(s - .005, pt[0]), pt, pq[:, j])) / .01 if mov else 0.0
    return q, v
feet = [m.body(n).id for n in LQ.FOOT_BODIES]; Rf = [Rot.from_matrix(d.xmat[b].reshape(3, 3)) for b in feet]
CART = {b for b in range(1, m.nbody) if 'cart' in m.body(m.body_rootid[b]).name}; PAIRS = {}
ROB = {b for b in range(m.nbody) if m.body_rootid[b] == m.body('pelvis').id}
hull = [LQ.hull_halfplanes(LQ.contact_points_xy(m, d, [n])) for n in LQ.FOOT_BODIES]; o0 = [d.xpos[b][:2].copy() for b in feet]
Rw0 = Rot.from_matrix(d.xmat[wrist].reshape(3, 3)); pw0 = Rw0.inv().apply(d.xpos[part] - d.xpos[wrist]); Rp0 = Rw0.inv() * Rot.from_matrix(d.xmat[part].reshape(3, 3))
law.start(0.0, d.qpos[7:50].copy(), d.qpos[3:7].copy(), u_prev=np.zeros(len(LQ.LEG_NAMES)), blend_s=float(os.environ.get('BENCH_BLEND_S', '0.01')))
u_prev = _LOADED_TAU if _LOADED_TAU is not None else np.asarray(law.step(0.0, d.qpos[7:50].copy(), d.qvel[6:49].copy(), d.qpos[3:7].copy(), d.qvel[3:6].copy()), float)   # STEP A: the law's own first value (coordinator)
law.start(0.0, d.qpos[7:50].copy(), d.qpos[3:7].copy(), u_prev=u_prev, blend_s=float(os.environ.get('BENCH_BLEND_S', '0.01')))
if os.environ.get('BENCH_V0') == '1':
    i_ = int(np.argmin(abs(np.asarray(z['time']) - T0))); v_ = np.zeros(m.nv); mj.mj_differentiatePos(m, v_, float(z['time'][i_ + 1] - z['time'][i_ - 1]), z['qpos'][i_ - 1], z['qpos'][i_ + 1]); d.qvel[:] = v_; print('start velocities from the recording: pelvis mm/s %s, deg/s %s' % (np.round(1e3 * v_[:3], 1).tolist(), np.round(np.degrees(v_[3:6]), 2).tolist()))
print('blend_s', os.environ.get('BENCH_BLEND_S', '1.5'), 'u_prev', np.round(u_prev, 2).tolist())
N = int(round(float(os.environ.get('BENCH_TSTOP', T_END)) / 0.001))
if _LOADED_TAU is not None:   # the saved state has no leg torque: apply the law's own saved torque before the first record (23 Dec)
    d.qfrc_applied[:] = 0; d.qfrc_applied[legd] = np.clip(_LOADED_TAU, -legf, legf); mj.mj_forward(m, d)
R0 = Rot.from_quat(q0[[4, 5, 6, 3]]); rec = {k: [] for k in 't pel_err_mm att_err_deg edge_mm cop_world fz tilt_deg tau slip_mm slip_deg arm_err_mrad other_contacts robot_rack_N part_rack_N foot_move_mm part_other part_pos part_quat qpos hand_N shelf_N shelf_f_N robot_self robot_other pw wq hand_tau hand_thumb_N hand_index_N pen_mm'.split()}; tw = time.time(); N = int(round(min(T_END, float(os.environ.get('BENCH_TSTOP', '1e9'))) / .001))
STEP_V2 = os.environ.get('STEPA_V2') == '1'
DIG = ['right_hand_thumb_1_joint', 'right_hand_thumb_2_joint', 'right_hand_index_0_joint', 'right_hand_index_1_joint']
TAU_T = np.array([1.0, 0.35, 0.48, 0.24]); GATED = False; GATE_RATIO = None   # S15 hold torques (Nm), magnitudes
# closing direction of each digit joint from the path: closed command at the check minus the open start (row 0)
_iq = {n: j for j, n in enumerate(pn)}
sys.path.insert(0, os.environ['STEPA_SCRIPTS']); import stepa_common as _SCg
DIR_FIXED = np.array([-1.0, -1.0, 1.0, 1.0])   # closing directions of thumb_1, thumb_2, index_0, index_1 (joint limits of the model)
DIR_PATH = np.array([np.sign(P['q'][int(np.argmin(abs(pt - 2.2)))][_iq[n]] - P['q'][0][_iq[n]]) for n in DIG]) if STEP_V2 else DIR_FIXED
if STEP_V2 and not np.array_equal(DIR_PATH, DIR_FIXED): raise SystemExit('refused: path closing directions %s differ from fixed %s' % (DIR_PATH.tolist(), DIR_FIXED.tolist()))
DIR_DIG = DIR_FIXED
_W0 = [int(d.warning[i].number) for i in range(len(d.warning))]; STOP = None   # MuJoCo warnings at the start (any later increase = instability)
for k in range(N + 1):
    tt = k * .001
    if k % 10 == 0 and (not np.all(np.isfinite(d.qpos)) or not np.all(np.isfinite(d.qvel)) or any(int(d.warning[i].number) != _W0[i] for i in range(len(d.warning)))):
        STOP = 'non-finite state or MuJoCo warning at %.3f s' % tt; break
    if k % 10 == 0:
        fz = [0., 0.]; cp = np.zeros((2, 2)); oc = 0; rr = pr = 0.0; po = 0; hand_N = shelf_n = shelf_f = 0.0; robot_self = 0; robot_other = 0; hand_thumb = hand_index = 0.0; pen_min = 0.0
        for i in range(d.ncon):
            c = d.contact[i]; b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            if part in (b1, b2):
                o_ = b2 if b1 == part else b1; fr_ = np.zeros(6); mj.mj_contactForce(m, d, i, fr_)
                if m.body(o_).name.startswith('right_hand'):
                    hand_N += float(np.linalg.norm(fr_[:3]))
                    if 'thumb' in m.body(o_).name: hand_thumb += float(np.linalg.norm(fr_[:3]))
                    elif 'index' in m.body(o_).name: hand_index += float(np.linalg.norm(fr_[:3]))
                    pen_min = max(pen_min, -float(c.dist))   # largest penetration so far (m); positive = inside
                elif o_ in CART: shelf_n += float(fr_[0]); shelf_f += float(np.hypot(fr_[1], fr_[2]))
            if b1 in ROB and b2 in ROB and not (m.body(b1).name.startswith('right_hand') and m.body(b2).name.startswith('right_hand')): robot_self += 1
            if (b1 in ROB) != (b2 in ROB):
                _r, _o = (b1, b2) if b1 in ROB else (b2, b1)
                if _o != part and _o not in CART and not (_o == 0 and _r in feet): robot_other += 1
            if (b1 in CART or b2 in CART) and ({b1, b2} & ROB or part in (b1, b2)):
                fr = np.zeros(6); mj.mj_contactForce(m, d, i, fr); f_ = float(np.linalg.norm(fr[:3]))
                if part in (b1, b2): pr += f_; PAIRS[('part', m.geom(c.geom1).name or m.geom(c.geom2).name)] = max(PAIRS.get(('part', m.geom(c.geom1).name or m.geom(c.geom2).name), 0.0), f_)
                else: rr += f_ + 1e-9; rb = b1 if b1 in ROB else b2; PAIRS[('robot', m.body(rb).name)] = max(PAIRS.get(('robot', m.body(rb).name), 0.0), f_)
            if part in (b1, b2) and not ({b1, b2} & CART) and not any(m.body(b).name.startswith('right_hand') for b in (b1, b2)): po += 1
            if not ({b1, b2} & ROB): continue
            if 0 in (b1, b2) and (b1 in feet or b2 in feet):
                f = feet.index(b1 if b1 in feet else b2); fr = np.zeros(6); mj.mj_contactForce(m, d, i, fr); fz[f] += fr[0]; cp[f] += fr[0] * c.pos[:2]
            elif not (part in (b1, b2)): oc += 1                       # robot against itself, floor (not feet) or anything else
        if STEP_V2:   # v2: torque per digit = kp * (command - position); gate at the end of the closing check (before the pull)
            _tq_r, _ = target(tt); _ht = np.array([kp[ACT.index(_n)] * (_tq_r[ACT.index(_n)] + off[ACT.index(_n)] - d.qpos[hq[ACT.index(_n)]]) for _n in DIG])
        else:
            _ht = np.zeros(4)
        if STEP_V2 and STOP is None and tt >= T_P0 + 2.2 - 1e-9 and not GATED:
            GATED = True; GATE_RATIO = _SCg.gate_ratio(_ht, DIR_DIG, TAU_T)     # positive = torque in the closing direction
            STOP_GATE_CONTACT = (hand_thumb, hand_index)
            if (not _SCg.gate_pass(GATE_RATIO)) or hand_thumb < 1.0 or hand_index < 1.0:   # both digits must carry >= 1 N contact force
                STOP = 'torque check failed before pull (ratio thumb_1, thumb_2, index_0, index_1 = %s; contact thumb %.2f N index %.2f N)' % (np.round(GATE_RATIO, 2).tolist(), hand_thumb, hand_index); break
        cp = np.array([cp[f] / max(fz[f], 1e-9) for f in (0, 1)]); ed = []
        for f in (0, 1): n_, dd_, _ = hull[f]; ed.append(1e3 * float(np.min(-(n_ @ cp[f] + dd_) / np.hypot(n_[:, 0], n_[:, 1]))))   # feet planted: hull of the start
        Rw = Rot.from_matrix(d.xmat[wrist].reshape(3, 3)); pw = Rw.inv().apply(d.xpos[part] - d.xpos[wrist]); Rp = Rw.inv() * Rot.from_matrix(d.xmat[part].reshape(3, 3)); tq, _ = target(tt)
        for kk, v in dict(t=tt, pel_err_mm=1e3 * (d.qpos[:3] - ref_xyz(tt)), att_err_deg=np.degrees((R0.inv() * Rot.from_quat(d.qpos[[4, 5, 6, 3]])).as_rotvec()), edge_mm=ed, cop_world=cp, fz=fz,
                          foot_move_mm=[1e3 * float(np.linalg.norm(d.xpos[b][:2] - o0[f])) for f, b in enumerate(feet)], part_other=po, tilt_deg=[np.degrees((Rf[f].inv() * Rot.from_matrix(d.xmat[b].reshape(3, 3))).magnitude()) for f, b in enumerate(feet)], tau=law_tau if k else u_prev, slip_mm=1e3 * np.linalg.norm(pw - pw0),
                          slip_deg=np.degrees((Rp0.inv() * Rp).magnitude()), arm_err_mrad=1e3 * (d.qpos[hq] - tq)[list(col)], other_contacts=oc, robot_rack_N=rr, part_rack_N=pr, part_pos=d.xpos[part].copy(), part_quat=d.xquat[part].copy(), qpos=d.qpos.copy(), hand_N=hand_N, shelf_N=shelf_n, shelf_f_N=shelf_f, robot_self=robot_self, robot_other=robot_other, pw=pw.copy(), wq=d.xquat[wrist].copy(), hand_tau=_ht, hand_thumb_N=hand_thumb, hand_index_N=hand_index, pen_mm=pen_min * 1e3).items(): rec[kk].append(v)
        if d.qpos[2] < q0[2] - .15: print('FALL at %.2f' % tt); break
        if not np.all(np.isfinite(d.qpos)): print('NOT FINITE at %.2f' % tt); break
    if k == N: break
    law_tau = np.clip(law.step(tt, d.qpos[7:50].copy(), d.qvel[6:49].copy(), d.qpos[3:7].copy(), d.qvel[3:6].copy()), -legf, legf); tq, tv = target(tt); d.qfrc_applied[:] = 0
    if os.environ.get('V4_ON') == '1':
        # SENSOR LABEL: joints, IMU attitude AND base position are the simulator TRUTH state (sensors taken as exact; not a sensor test); no simulator friction value
        _qf = d.qpos.copy()                                 # base pose from the recorded truth (labelled); sensors exact
        _r4 = OBS.step(tt - T_P0, V4_PULL0, _qf, PREV_APPLIED[0])   # previous step's applied leg torque (fix: no same-step feedback)
        law_tau = np.clip(law_tau + DUF * _r4, -legf, legf)     # compensation, then the same clip as the law
        PREV_APPLIED[0] = np.asarray(law_tau, float).copy()
        rec4['r4'].append(_r4); rec4['tau_applied'].append(np.asarray(law_tau, float).copy())
    d.qfrc_applied[legd] = law_tau; d.qfrc_applied[hv] += d.qfrc_bias[hv] + np.where(hand, 0.0, part_comp()) + kp * (tq + off - d.qpos[hq]) + kd * (tv - d.qvel[hv]); mj.mj_step(m, d)
    if os.environ.get('V4_ON') == '1': rec4['qfrc_applied_all'].append(np.asarray(d.qfrc_applied[hv], float).copy())   # applied arm, waist, hand torques (recorded after the step; qfrc_applied is not changed by the step)
if os.environ.get('BENCH_SAVE_STATE'): np.savez(os.environ['BENCH_SAVE_STATE'], qpos=d.qpos.copy(), qvel=d.qvel.copy(), tau=np.asarray(law_tau, float).copy())
o = {k: np.asarray(v) for k, v in rec.items()}; o.update({k: np.asarray(v) for k, v in rec4.items()} if os.environ.get('V4_ON') == '1' else {}); o.update(ki_att=np.array(law.ki_att), arm_cols=np.array([ACT[a] for a in col]), t_path0=np.array(T_P0), path_end=np.array(T_P0 + pt[-1] - pt[0]), att_weight=np.array(att), react=np.array(react), wall_s=np.array(time.time() - tw)); np.savez(out, **o)
# verdict (23 Dec, revision 3): criteria in stepa_common; an early stop is always NOT PASSED
sys.path.insert(0, os.environ['STEPA_SCRIPTS']) if os.environ.get('STEPA_SCRIPTS') else (_ for _ in ()).throw(SystemExit('refused: STEPA_SCRIPTS unset'))
import stepa_common as SC, hashlib as _hl
from scipy.spatial.transform import Rotation as _R
PLANNED = min(float(os.environ.get('BENCH_TSTOP', T_END)), T_END)
EARLY = (STOP is not None) or float(o['t'][-1]) < PLANNED - 0.0105
T_CLOSE = T_P0 + 2.0
if os.environ.get('BENCH_PHASES_JSON'):   # 23 Dec: windows from the path's own phase table (pull end, start of opening), pull length from env
    import json as _js; _ph = {p_['phase']: float(p_['end_t']) for p_ in _js.load(open(os.environ['BENCH_PHASES_JSON']))['phases']}
    T_PULL1 = T_P0 + _ph['pull']; T_OPEN = T_P0 + _ph['rest2']; PULL_MM = float(os.environ['BENCH_PULL_MM'])
else:                                       # 90 mm path (unchanged): pull end 6.0 s, opening 7.0 s
    T_OPEN = T_P0 + 7.0; T_PULL1 = T_P0 + 6.0; PULL_MM = 90.0
_rel = _R.from_quat(o['wq'][:, [1, 2, 3, 0]]).inv() * _R.from_quat(o['part_quat'][:, [1, 2, 3, 0]])
o['slip_win_mm'] = np.full(len(o['t']), np.nan); o['slip_win_deg'] = np.full(len(o['t']), np.nan)
if o['t'][-1] >= T_CLOSE:
    _tc = int(np.argmax(o['t'] >= T_CLOSE - 1e-9))
    o['slip_win_mm'] = 1e3 * np.linalg.norm(o['pw'] - o['pw'][_tc], axis=1)
    o['slip_win_deg'] = np.degrees((_rel[_tc].inv() * _rel).magnitude())
if os.environ.get('STEPA_SHORT') == '1':
    RES = SC.criteria_short(o, T_P0=T_P0, T_END=T_END)
    if GATE_RATIO is None: RES['torque_gate_reached'] = (None, 'the check window was reached (gate evaluated)', False)
    for _i, _d in enumerate(['thumb_1', 'thumb_2', 'index_0', 'index_1']):
        if GATE_RATIO is not None: RES['torque_gate_%s' % _d] = (round(float(GATE_RATIO[_i]), 3), '>= 0.8 of target at the check', bool(GATE_RATIO[_i] >= 0.8))
    _short_done = True
else:
    _short_done = False
RES = RES if _short_done else SC.criteria(o, t_close=T_CLOSE if o['t'][-1] >= T_OPEN else None, t_open=T_OPEN if o['t'][-1] >= T_OPEN else None,
                  t_pull0=T_P0 + 2.0, t_pull1=T_PULL1, t_end=T_END if not EARLY else None, pull_mm=PULL_MM)
f0 = float(o['fz'][0].sum()); RES['first_record_foot_sum_N'] = (round(f0, 1), '320 to 350 N', bool(320 <= f0 <= 350))
RES['L_pressure_edge_min_mm'] = (float(o['edge_mm'].min()), '>= 10 mm inside', bool(o['edge_mm'].min() >= 10))
RES['robot_rack_max_N'] = (round(float(o['robot_rack_N'].max()), 3), '= 0 N', bool(o['robot_rack_N'].max() == 0))
RES['early_stop'] = (float(o['t'][-1]), 'run reaches the planned stop %.3f s' % PLANNED, not EARLY)
REC_ONLY = {'part_hand_max_N': round(float(o['hand_N'].max()), 3), 'part_shelf_normal_max_N': round(float(o['shelf_N'].max()), 3),
            'part_shelf_friction_max_N': round(float(o['shelf_f_N'].max()), 3)}
line = '; '.join('%s = %s (%s) %s' % (k, (round(v[0], 3) if isinstance(v[0], float) else v[0]), v[1], 'PASS' if v[2] else 'FAIL') for k, v in RES.items())
line += ' | recorded only: ' + ', '.join('%s = %s' % kv for kv in REC_ONLY.items())
np.savez(out, **dict(o))                                  # saved again with the window arrays and the verdict inputs
if EARLY:
    print('NOT PASSED (early stop at %.3f s of %.3f s planned; %s) | %s' % (float(o['t'][-1]), PLANNED, STOP or 'planned stop not reached', line))
elif PLANNED < T_END - 0.01:
    print('start check complete (run cut at %.2f s, no run verdict) | %s' % (PLANNED, line))
else:
    print('PASS' if all(v[2] for v in RES.values()) else 'NOT PASSED', '|', line)
