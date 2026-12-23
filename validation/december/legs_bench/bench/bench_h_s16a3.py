# NOT REVIEWED YET. Diagnostic bench, simulation only. Some bench inputs are simulator truth (attitude, pelvis, part and
# contacts): evaluation and bench setup only, not a design of the robot's control. Local paths are environment variables (see --help).
# BENCH v12 = v8 + BENCH_BLEND_S (fade of the last torque, default 1.5), BENCH_TSTOP (end early), BENCH_V0=1 (start velocities from the recording), BENCH_TAU_T (time of the last applied torque)
# INSERTION ON THE LEGS, BENCH v8 (lead), DIAGNOSTIC: robot placed in the recorded state of a walk (BENCH_RUN, BENCH_T0), body held by the
# hold law alone (feet on the floor, nothing fixed), the right arm follows a planned path into the slot. Racks and all parts stay in place
# (BENCH_AWAY=1 moves them away: balance only). The path is planned with the TRUE start pose: placed start, no sensors in the loop, no release. Law inputs: joints, rates, IMU attitude (true quaternion, noise-free), gyro. Everything else is
# evaluation. usage: s16/armhold/bench_h_s16a3.py CODE_DIR PATH.npz OUT.npz ATT_WEIGHT REACT(0/1) [T_PATH0=2.0] [T_AFTER=3.0]
import sys, time, os
def need(k):
    v = os.environ.get(k)
    if v is None or v == '':
        sys.exit('missing environment variable %s: see the usage (--help)' % k)
    return v
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
USAGE = """Usage: python -B bench_h_s16a3.py CODE_DIR PATH.npz OUT.npz ATT_WEIGHT REACT(0/1) [T_PATH0=2.0] [T_AFTER=3.0]
Environment: TRIM_ROOT (folder with g1_free.xml), BENCH_RUN (recorded walk folder with trajectory.npz and bus.npz),
BENCH_T0 (start time in the recording, s), BENCH_MODULES (trimstack folder of the release code, for the guard and phases;
bench10 only), ARMHOLD_KI, BENCH_* switches as in the header. CODE_DIR must contain trimstack/ (frozen law code).
Outputs an npz with the run records and a PASS / NOT PASSED line. The registrations of the runs list the switches they used."""
if len(sys.argv) < 6 or sys.argv[1] in ('-h', '--help'):
    print(USAGE)
    print('ended: no run (give the arguments shown above)' if len(sys.argv) < 6 else 'ended: help shown')
    sys.exit(0 if len(sys.argv) > 1 and sys.argv[1] in ('-h', '--help') else 2)

CODE, path_file, out, att, react = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), sys.argv[5] == '1'
T_P0 = float(sys.argv[6]) if len(sys.argv) > 6 else 2.0; T_AFTER = float(sys.argv[7]) if len(sys.argv) > 7 else 3.0
sys.path.insert(0, CODE)
from trimstack import insert_cont as IC
import subprocess as _sp0
assert _sp0.run(["git", "-C", CODE, "rev-parse", "--short=9", "HEAD"], capture_output=True, text=True).stdout.strip() == "16a02b16c", "wrong commit"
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
d.qpos[:] = q0; mj.mj_forward(m, d)
P = {'t': np.array([0.0, 1.0]), 'q': np.tile(np.array([q0[m.joint(n).qposadr[0]] for n in IC.PATH_JOINTS]), (2, 1)), 'joint_names': np.array(list(IC.PATH_JOINTS))}; pt, pq, pn = np.asarray(P['t'], float), np.asarray(P['q'], float), [str(n) for n in P['joint_names']]
T_END = T_P0 + (pt[-1] - pt[0]) + T_AFTER; wrist = m.body('right_wrist_yaw_link').id; part = m.body(HELD).id; mp = float(m.body_mass[part])
SH = (np.asarray(P['base_target_pos'], float) - np.asarray(P['base_arrival_pos'], float)) if os.environ.get('BENCH_SHIFT') == '1' else np.zeros(3); T_SH = float(P['pelvis_move_s']) if SH.any() else 1.0
def ref_xyz(tt): u = min(max((tt - T_P0) / T_SH, 0.0), 1.0); return q0[:3] + (3 * u * u - 2 * u ** 3) * SH
_R = d.xmat[wrist].reshape(3, 3); com_w = _R.T @ (d.xipos[part] - d.xpos[wrist])
# ---- S0-16a3 H law (commit 16a02b16c): built from the stand pose sampled over 0.2 s before 27.180 s (sensors joints, truth attitude); pelvis and W from truth at 27.180 s (DIAGNOSTIC)
import subprocess as _sp
from trimstack import insert_cont as IC
assert IC.H_BUILD_S == 0.5 and IC.H_MOVE_DEG == 3.0 and IC.H_MOVE_MM == 8.0 and IC.H_AGE_S == 1.0 and IC.H_AVG_S == 0.2, 'H constants differ'
bus = np.load(RUN + '/bus.npz', allow_pickle=True); S = np.asarray(bus['sensors'], float); DT = float(bus['dt'])
zt = np.asarray(z['time'], float); ZQ = np.asarray(z['qpos'], float)
def srow(t1): return S[int(round((t1 - IC.H_AVG_S) / DT)) + 1: int(round(t1 / DT)) + 1, :43]
def qwin(t1): sel = (zt > t1 - IC.H_AVG_S + 1e-9) & (zt <= t1 + 1e-9); return ZQ[sel, 3:7]
def qmean(Q):
    ref = Q[0]; Q = np.array([q if np.dot(q, ref) >= 0 else -q for q in Q]); mm = Q.mean(0); return mm / np.linalg.norm(mm)
def near(t1):
    k = int(np.searchsorted(zt, t1)); k = min(max(k, 1), len(zt) - 1)
    if abs(zt[k] - t1) < 1e-9: return ZQ[k].copy(), float(zt[k])
    w = (t1 - zt[k - 1]) / (zt[k] - zt[k - 1]); qq = (1 - w) * ZQ[k - 1] + w * ZQ[k]; qq[3:7] /= np.linalg.norm(qq[3:7]); return qq, float(t1)
T_H = float(os.environ.get('BENCH_TH', '27.18')); T_S = float(need('BENCH_T0'))
JH = srow(T_H).mean(0); quatH = qmean(qwin(T_H)); qH, tH_used = near(T_H)
d2 = mj.MjData(m); d2.qpos[:] = qH; mj.mj_forward(m, d2)
Rw_ = d2.xmat[wrist].reshape(3, 3); Rp_ = d2.xmat[part].reshape(3, 3)
W = np.eye(4); W[:3, :3] = Rw_.T @ Rp_; W[:3, 3] = Rw_.T @ (d2.xpos[part] - d2.xpos[wrist]); com_cad = Rp_.T @ (d2.xipos[part] - d2.xpos[part])
qH_arm = np.tile(JH[[m.joint(n).qposadr[0] - 7 for n in IC.PATH_JOINTS]], (2, 1))
print('H sample check: sensors joints minus truth joints at %.3f s, max %.3f deg (same joint order expected)' % (tH_used, np.degrees(np.max(np.abs(JH - qH[7:50])))), flush=True)
tw_ = time.perf_counter(); law = AL.build_hold_law_alias(m, qH_arm, IC.PATH_JOINTS, JH, quatH, qH[:3], wrist, mp, W, com_cad) if hasattr(AL, 'build_hold_law_alias') else __import__('trimstack.armhold_law', fromlist=['x']).build_hold_law(m, qH_arm, IC.PATH_JOINTS, JH, quatH, qH[:3], wrist, mp, W, com_cad); h_wall = time.perf_counter() - tw_
print('H law built from sensors %.3f s (2 equal rows), truth pelvis and W at %.3f s; build wall %.3f s (H_BUILD_S 0.5 s fixed, usable from %.3f s); module %s; commit %s' % (T_H, tH_used, h_wall, T_H + IC.H_BUILD_S, __import__('os').path.abspath(AL.__file__), _sp.run(['git', '-C', CODE, 'rev-parse', '--short=9', 'HEAD'], capture_output=True, text=True).stdout.strip()), flush=True)
JS = srow(T_S).mean(0); quatS = qmean(qwin(T_S)); qS, _ = near(T_S)
def ankle_mid(qf):
    # same definition as the v13 table (h_move.py): feet midpoint with the pelvis at the origin, pelvis orientation kept
    qf = np.array(qf, float); qf[0:3] = 0.0; d2.qpos[:] = qf; mj.mj_kinematics(m, d2); feet = [d2.xpos[m.body(n).id] for n in LQ.FOOT_BODIES]
    return np.mean(feet, axis=0)
mv_deg = float(np.degrees(np.max(np.abs(JS - JH)))); mv_att = float(np.degrees(2.0 * np.arccos(min(1.0, abs(float(np.dot(quatS, quatH))))))); mv_mm = 1e3 * float(np.linalg.norm(ankle_mid(qS) - ankle_mid(qH)))
print('MOVE over 0.5 s (%.3f -> %.3f s, H pose vs pose at the start): joints max %.3f deg (limit 0.3), attitude %.3f deg (limit 0.3), ankle midpoint %.2f mm (limit 2.0; truth FK, pelvis frame) -> %s' % (T_H, T_S, mv_deg, mv_att, mv_mm, 'EXCEEDED: the real code would rebuild; this bench does NOT show the real case' if (mv_deg > 0.3 or mv_att > 0.3 or mv_mm > 2.0) else 'within limits'), flush=True)
tt_ = None
# (law from the H block above)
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
off = (tau_rec - d.qfrc_bias[hv] - np.where(hand, 0.0, part_comp())) / kp; base = q0[hq].copy(); col = {ACT.index(n): j for j, n in enumerate(pn)}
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
if os.environ.get('BENCH_RETAKE') == '1':                             # H6b: free-body correction at the take-over tick (state at the start), truth pelvis and W
    _Rw = d.xmat[wrist].reshape(3, 3); _Rp = d.xmat[part].reshape(3, 3); _WS = np.eye(4); _WS[:3, :3] = _Rw.T @ _Rp; _WS[:3, 3] = _Rw.T @ (d.xpos[part] - d.xpos[wrist])
    _u = law.retake(d.qpos[7:50].copy(), d.qpos[3:7].copy(), d.qpos[0:3].copy(), _WS)
    print('H6b retake at start: refused' if _u is None else 'H6b retake at start: u0 applied', law.linear_status, flush=True)
    if _u is None: raise SystemExit('H6b: take-over refused at the start (pressure point): not a run; report it')
law.start(0.0, d.qpos[7:50].copy(), d.qpos[3:7].copy(), u_prev=u_prev, blend_s=float(os.environ.get('BENCH_BLEND_S', '1.5')))
if os.environ.get('BENCH_V0') == '1':
    i_ = int(np.argmin(abs(np.asarray(z['time']) - T0))); v_ = np.zeros(m.nv); mj.mj_differentiatePos(m, v_, float(z['time'][i_ + 1] - z['time'][i_ - 1]), z['qpos'][i_ - 1], z['qpos'][i_ + 1]); d.qvel[:] = v_; print('start velocities from the recording: pelvis mm/s %s, deg/s %s' % (np.round(1e3 * v_[:3], 1).tolist(), np.round(np.degrees(v_[3:6]), 2).tolist()))
print('blend_s', os.environ.get('BENCH_BLEND_S', '1.5'), 'u_prev', np.round(u_prev, 2).tolist())
R0 = Rot.from_quat(q0[[4, 5, 6, 3]]); rec = {k: [] for k in 't pel_err_mm att_err_deg edge_mm cop_world fz tilt_deg tau slip_mm slip_deg arm_err_mrad other_contacts robot_rack_N part_rack_N foot_move_mm part_other part_pos part_quat qpos'.split()}; tw = time.time(); N = int(round(min(T_END, float(os.environ.get('BENCH_TSTOP', '1e9'))) / .001))
for k in range(N + 1):
    tt = k * .001
    if k % 10 == 0:
        fz = [0., 0.]; cp = np.zeros((2, 2)); oc = 0; rr = pr = 0.0; po = 0
        for i in range(d.ncon):
            c = d.contact[i]; b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            if (b1 in CART or b2 in CART) and ({b1, b2} & ROB or part in (b1, b2)):
                fr = np.zeros(6); mj.mj_contactForce(m, d, i, fr); f_ = float(np.linalg.norm(fr[:3]))
                if part in (b1, b2): pr += f_; PAIRS[('part', m.geom(c.geom1).name or m.geom(c.geom2).name)] = max(PAIRS.get(('part', m.geom(c.geom1).name or m.geom(c.geom2).name), 0.0), f_)
                else: rr += f_ + 1e-9; rb = b1 if b1 in ROB else b2; PAIRS[('robot', m.body(rb).name)] = max(PAIRS.get(('robot', m.body(rb).name), 0.0), f_)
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
                          slip_deg=np.degrees((Rp0.inv() * Rp).magnitude()), arm_err_mrad=1e3 * (d.qpos[hq] - tq)[list(col)], other_contacts=oc, robot_rack_N=rr, part_rack_N=pr, part_pos=d.xpos[part].copy(), part_quat=d.xquat[part].copy(), qpos=d.qpos.copy()).items(): rec[kk].append(v)
        if d.qpos[2] < q0[2] - .15: print('FALL at %.2f' % tt); break
        if not np.all(np.isfinite(d.qpos)): print('NOT FINITE at %.2f' % tt); break
    if k == N: break
    law_tau = np.clip(law.step(tt, d.qpos[7:50].copy(), d.qvel[6:49].copy(), d.qpos[3:7].copy(), d.qvel[3:6].copy()), -legf, legf); tq, tv = target(tt); d.qfrc_applied[:] = 0
    d.qfrc_applied[legd] = law_tau; d.qfrc_applied[hv] += d.qfrc_bias[hv] + np.where(hand, 0.0, part_comp()) + kp * (tq + off - d.qpos[hq]) + kd * (tv - d.qvel[hv]); mj.mj_step(m, d)
o = {k: np.asarray(v) for k, v in rec.items()}; o.update(ki_att=np.array(getattr(law, 'ki_att', 0.0)), arm_cols=np.array([ACT[a] for a in col]), t_path0=np.array(T_P0), path_end=np.array(T_P0 + pt[-1] - pt[0]), att_weight=np.array(att), react=np.array(react), wall_s=np.array(time.time() - tw)); np.savez(out, **o)
e = np.linalg.norm(o['pel_err_mm'], axis=1); a = np.linalg.norm(o['att_err_deg'], axis=1); ok = o['edge_mm'].min() >= 10 and e.max() <= 3 and a.max() <= .5 and tt >= T_END - .01
held = o['slip_mm'].max() < 25 and o['part_pos'][-1][2] > q0[2] and o['part_other'].max() == 0; planted = o['foot_move_mm'].max() < 3 and o['fz'].min() > 50; ok = ok and held and planted and o['other_contacts'].max() == 0 and o['robot_rack_N'].max() == 0 and o['part_rack_N'].max() <= 20
r = slice(1, None); a = np.linalg.norm(o['att_err_deg'], axis=1); ed = o['edge_mm']; fz = o['fz']
print('ROW 0 (t=%.3f s, excluded from the limits): edge L %.1f R %.1f mm, Fz L %.1f R %.1f N, turn %.3f deg' % (o['t'][0], ed[0, 0], ed[0, 1], fz[0, 0], fz[0, 1], a[0]), flush=True)
turn = float(a[r].max()); t_turn = float(o['t'][r][a[r].argmax()]); mL, mR = float(ed[r, 0].min()), float(ed[r, 1].min()); fzmin = float(fz[r].min())
okH = turn < 0.5 and mL >= 10 and mR >= 10 and fzmin > 50 and o['t'][-1] >= T_END - 0.01
print('H BENCH RESULT (rows from 1 on, from %.3f s to %.2f s; DIAGNOSTIC, not a run): %s | body turn max %.3f deg (t %.2f, limit 0.5) | right margin min %.1f mm, left margin min %.1f mm (limit 10) | Fz min %.1f N (limit 50) | end %.2f of %.2f s | wall %.0f s' % (T_S, T_S + T_END, 'PASSED' if okH else 'NOT PASSED', turn, t_turn, mR, mL, fzmin, tt, T_END, o['wall_s']), flush=True)
print('margins by 0.5 s (R, L mm):', [(round(float(o['t'][k]), 2), round(float(ed[k, 1]), 1), round(float(ed[k, 0]), 1)) for k in range(0, len(o['t']), 500)])
