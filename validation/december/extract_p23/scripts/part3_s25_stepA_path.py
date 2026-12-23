"""Arm and finger path for S25 step A (UNREVIEWED; offline; read-only). Outer grip (c80 shifted 3 mm along part z) at pull 0,
wide opening first (thumb and index beyond the open posture toward the joint limit, margin 0.05 rad, widest with 3 mm to the rack).
Timeline (path time, s): rest 1, close 1, pull 0 -> 0.17 over 4 (wrist rigid with the part), rest 1, open 1, back out 60 mm along -x
over 2, rest 2. Writes an npz for bench13 (keys t, q, joint_names, base_target_pos, base_arrival_pos, pelvis_move_s) and a JSON table
of clearances per 0.1 s (wrist/forearm/palm to rack, finger to rack and to part, arm to torso, body to rack, IK margin).
Usage: OUT.npz OUT.json"""
import sys, os, json, importlib.util
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
OUT_NPZ = os.path.realpath(sys.argv[1]); OUT_JSON = os.path.realpath(sys.argv[2])
if os.path.commonpath([OUT_NPZ, os.path.realpath(os.environ['TRIM_ROOT'])]) == os.path.realpath(os.environ['TRIM_ROOT']):
    raise SystemExit('refused: output inside TRIM_ROOT')
_saved = sys.argv; sys.argv = ['x', 'none', OUT_JSON]
spec = importlib.util.spec_from_file_location('G', os.path.join(HERE, 'part3_regrip_closing.py'))
G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
sys.argv = _saved
P = G.P; M, D = P.M, P.D; P.PEN_MAX = 0.0026; P.JMARGIN = 0.05
sys.path.insert(0, HERE)
import stepa_common
ST = stepa_common.load_state()          # refuses without STEPA_STATE
SQUEEZE_DEPTH = 2.0e-3                 # v1: squeeze each digit to 2.0 mm penetration after first contact (declared)
V2 = os.environ.get('STEPA_V2') == '1'  # v2: close to TORQUE: command = first-contact posture + offset (torque = kp * offset)
SHORT = os.environ.get('STEPA_SHORT') == '1'   # v2 short test: closing, check, 10 mm pull, hold, open
OFFS = {}
if V2:
    _raw = os.environ['STEPA_TORQUE_OFFSETS']   # required, e.g. thumb_1:0.20,thumb_2:0.07,index_0:0.10,index_1:0.05 (rad)
    OFFS = {k.strip(): float(v) for k, v in (x.split(':') for x in _raw.split(','))}
    if set(OFFS) != {'thumb_1', 'thumb_2', 'index_0', 'index_1'}: raise SystemExit('refused: STEPA_TORQUE_OFFSETS must give thumb_1, thumb_2, index_0, index_1')
PULL_DUR = float(os.environ.get('STEPA_PULL_S', '4.0'))
S = P.SETTLED['S25']
Rp = Rot.from_quat([S['quat_wxyz'][1], S['quat_wxyz'][2], S['quat_wxyz'][3], S['quat_wxyz'][0]]).as_matrix()
neigh = {g['label']: g for g in json.load(open(os.environ['STEPA_NEIGH']))}   # c80 neighbour grips file (required env var)
g = neigh['shift_ax2_-3mm']; p22 = np.asarray(S['pos'], float) - [0.22, 0, 0]
Ht = Rp.T @ (np.array(g['wrist']) - p22); HR = Rp.T @ np.array(g['R'])
ARMJ = [n for n in P.ARM] + [P.WAIST]; FINJ = list(P.FINGER)
NAMES = ARMJ + FINJ
QRUN0 = ST['qpos'].copy()              # the settled state is the only start state (base, posture, part)
def pelvis():
    D.qpos[:] = QRUN0
def part_pose(p):
    return np.asarray(S['pos'], float) + [-p, 0, 0]
BACK_VEC = np.array([-1.0, 0.0, 0.0])
if os.environ.get('STEPA_BACK_OUT15', '0') == '1': BACK_VEC = Rot.from_euler('z', 15, degrees=True).apply(np.array([-1.0, 0.0, 0.0]))
def wrist_at(p, back=0.0):
    pp = part_pose(p)
    return pp + Rp @ Ht + BACK_VEC * back, Rp @ HR
# finger postures: wide (thumb and index beyond open toward limits, s = 1), open (default), closed (TI, f = 1)
pelvis(); mj.mj_forward(M, D)
_pa = M.jnt_qposadr[M.body('part_S25').jntadr[0]]; S = dict(S); S['pos'] = D.qpos[_pa:_pa + 3].copy(); S['quat_wxyz'] = D.qpos[_pa + 3:_pa + 7].copy()   # wrist targets from the settled part pose
Rp = Rot.from_quat([S['quat_wxyz'][1], S['quat_wxyz'][2], S['quat_wxyz'][3], S['quat_wxyz'][0]]).as_matrix()
q_seed = D.qpos.copy()
qref, _ = P.ik(QRUN0, *wrist_at(0.0))
# closing stop fractions per digit group from the own-finger closing check (default open start, 2.6 mm limit)
_qd, _ = P.ik(QRUN0, *wrist_at(0.0))
_ok, _why, _qa, TOUCHED = G.close_per_finger(_qd, 'TI')
if not _ok: raise SystemExit('closing failed on the settled part: %s' % _why)
TOUCH_FIRST = dict(TOUCHED)
# squeeze: each digit (in order) continues past its first contact until its own penetration reaches SQUEEZE_DEPTH
DEPTH_OUT = {}; _qs = _qa.copy()
for _g in ([] if V2 else P.PATTERNS['TI']):
    _f = TOUCHED[_g]
    while True:
        _f = round(_f + 0.01, 4)
        if _f > 1 + 1e-9: raise SystemExit('squeeze: digit %s cannot reach %.1f mm' % (_g, SQUEEZE_DEPTH * 1e3))
        G.set_group(_qs, 'TI', _g, min(_f, 1.0))
        _cons = G.part_contacts(_qs)
        if any(c['dist'] < -P.PEN_MAX for c in _cons): raise SystemExit('squeeze: penetration limit in %s' % _g)
        if any(c['robot_body'] not in G.FB for c in _cons): raise SystemExit('squeeze: non-finger contact in %s' % _g)
        _gd = [c['dist'] for c in _cons if P.group_of(c['robot_body']) == _g]
        if _gd and min(_gd) < -SQUEEZE_DEPTH: break
    TOUCHED[_g] = min(_f, 1.0); DEPTH_OUT[_g] = round(-min(_gd) * 1e3, 3)
print('closing: first contact', TOUCH_FIRST, 'squeezed to', TOUCHED, 'depth mm per digit', DEPTH_OUT, flush=True)
def fingers(q, s_t=1.0, s_i=1.0, f=0.0):
    qq = q.copy()
    base = G.init_open(q, 'TI'); close_q = base.copy()
    for n, v in P.finger_target('TI', 1.0).items(): close_q[P.JQ[n]] = v
    for n in P.FINGER:
        grp = 'thumb' if 'thumb' in n else ('index' if 'index' in n else None)
        if grp is not None:
            frac = TOUCHED.get(grp, 1.0)
            close_q[P.JQ[n]] = base[P.JQ[n]] + frac * (close_q[P.JQ[n]] - base[P.JQ[n]])
            if V2:   # command beyond first contact by the torque offset, in the closing direction
                _short = n.replace('right_hand_', '').replace('_joint', '')
                _dir = np.sign(close_q[P.JQ[n]] - base[P.JQ[n]]) or 1.0
                if _short in OFFS: close_q[P.JQ[n]] += _dir * OFFS[_short]
    full_q = base.copy()
    for n, v in P.finger_target('TI', 1.0).items(): full_q[P.JQ[n]] = v
    for n in P.FINGER:
        b = base[P.JQ[n]]; c = full_q[P.JQ[n]]
        if 'thumb' in n: s = s_t
        elif 'index' in n: s = s_i
        else: s = 0.0
        w = b + s * (b - c)
        w = min(max(w, P.LO[n] + 0.05), P.HI[n] - 0.05) if s != 0.0 else b
        ctgt = close_q[P.JQ[n]]
        qq[P.JQ[n]] = w + f * (ctgt - w)
    return qq
def ik_row(q_prev, p, back, fing):
    G.set_pull(p); pelvis(); mj.mj_forward(M, D)
    xyz, R = wrist_at(p, back)
    qq, ok = P.ik(q_prev, xyz, R)
    qq = fingers(qq, *fing) if fing is not None else qq
    return qq, ok
rows = []; qprev = QRUN0.copy()
def add(t, q):
    rows.append((t, q.copy()))
# phases, 0.01 s rows
phases = []
phases.append(('rest', 1.0, 0.0, 0.0, (1.0, 1.0, 0.0)))       # wide open, wrist at 0
phases.append(('close', 1.0, 0.0, 0.0, None))                   # f 0 -> 1
PULL_END = float(os.environ.get('STEPA_PULL', '0.17')); BACK_MM = float(os.environ.get('STEPA_BACK_MM', '60')); BACK_OUT15 = os.environ.get('STEPA_BACK_OUT15', '0') == '1'
if SHORT: phases.append(('check', 0.2, 0.0, 0.0, (1.0, 1.0, 1.0)))   # v2: closed at first-contact + offset, torque check window
phases.append(('pull', PULL_DUR, 0.0, PULL_END, (1.0, 1.0, 1.0)))         # pull 0 -> PULL_END, closed
phases.append(('rest2', 1.0, PULL_END, PULL_END, (1.0, 1.0, 1.0)))       # rest closed at PULL_END
phases.append(('open', 1.0, PULL_END, PULL_END, None))                  # f 1 -> 0 (open wide)
phases.append(('back', 2.0, PULL_END, PULL_END, (1.0, 1.0, 0.0)))        # back out BACK_MM along -x (or 15 deg out) with wide open
phases.append(('rest3', 2.0, PULL_END, PULL_END, (1.0, 1.0, 0.0)))
t = 0.0; tab = []
pdesc = []
for name, dur, p0, p1, fing in phases:
    n = int(round(dur / 0.01))
    for k in range(n + 1 if name == 'rest' and False else n):
        u = (k + 1) / n
        if name == 'rest':
            p, back, f = 0.0, 0.0, 0.0; s_t, s_i = 1.0, 1.0
        elif name == 'close':
            p, back, f = 0.0, 0.0, u; s_t, s_i = 1.0, 1.0
        elif name == 'check':
            p, back, f = 0.0, 0.0, 1.0; s_t, s_i = 1.0, 1.0
        elif name == 'pull':
            p, back, f = p0 + u * (p1 - p0), 0.0, 1.0; s_t, s_i = 1.0, 1.0
        elif name == 'rest2':
            p, back, f = PULL_END, 0.0, 1.0; s_t, s_i = 1.0, 1.0
        elif name == 'open':
            p, back, f = PULL_END, 0.0, 1.0 - u; s_t, s_i = 1.0, 1.0
        elif name == 'back':
            p, back, f = PULL_END, BACK_MM * 1e-3 * u, 0.0; s_t, s_i = 1.0, 1.0
        else:
            p, back, f = PULL_END, BACK_MM * 1e-3, 0.0; s_t, s_i = 1.0, 1.0
        if name == 'rest':
            qf = QRUN0.copy()                    # rest rows hold the settled state exactly (row 0 = start state)
        else:
            q_sol, ok = ik_row(qprev, p, back, None)
            if not ok: raise SystemExit('IK failed in phase %s at t=%.3f s: no path written' % (name, t))
            qprev = q_sol
            if name == 'close':                  # blend arm and waist from the settled posture to the grip posture (no jump at 1.00 s)
                _sm = 3 * u * u - 2 * u ** 3; q_sol = q_sol.copy()
                for _n in ARMJ: _j = P.JQ[_n]; q_sol[_j] = QRUN0[_j] + _sm * (q_sol[_j] - QRUN0[_j])
            qf = fingers(q_sol, s_t, s_i, f)
        t += 0.01
        tab.append((round(t, 3), name, p, back, f, qf.copy()))
    pdesc.append(dict(phase=name, end_t=round(t, 3)))
T = np.array([r[0] for r in tab]); Q = np.array([r[5] for r in tab])
t0 = np.concatenate([[0.0], T]); Q0 = np.vstack([Q[:1], Q])
qall = np.vstack([Q0[:1], Q0])
arm_idx = [P.JQ[n] for n in NAMES]
q_path = np.array([[r[5][P.JQ[n]] for n in NAMES] for r in tab])
# CHECKER (23 Dec): start hand pose within 2 mm of the passed run at row 0; closing hand track (part frame) within 0.5 mm and 0.15 deg of the passed run at every closing row
D.qpos[:] = QRUN0; mj.mj_forward(M, D)
def _hand_rel_part(qfull):
    D.qpos[:] = qfull; mj.mj_forward(M, D)
    _pb = M.body('part_S25').id
    _Rpt = D.xmat[_pb].reshape(3, 3)
    return _Rpt.T @ (D.xpos[P.HB] - D.xpos[_pb])
_REF = np.asarray(np.load(os.environ['STEPA_REF_STATE'], allow_pickle=True)['qpos'], float)   # the passed run's settled start (required)
_hand_err_mm = 1e3 * float(np.linalg.norm(_hand_rel_part(QRUN0) - _hand_rel_part(_REF)))
def _rel_pose(state_q, names_, qvals):
    """Hand pose relative to the part (part frame) for a state and joint values: the same hand-space quantity for both runs."""
    D.qpos[:] = state_q
    for _n, _v in zip(names_, qvals): D.qpos[M.joint(_n).qposadr[0]] = _v
    mj.mj_forward(M, D); _pb = M.body('part_S25').id; _Rp = D.xmat[_pb].reshape(3, 3)
    return _Rp.T @ (D.xpos[P.HB] - D.xpos[_pb]), _Rp.T @ D.xmat[P.HB].reshape(3, 3)
_REFP = np.load(os.environ['STEPA_REF_PATH'], allow_pickle=True)     # the passed run's path (required)
_rt = np.asarray(_REFP['t'], float); _rq = np.asarray(_REFP['q'], float); _rn = [str(n) for n in _REFP['joint_names']]
_rsel = np.where((_rt > 1.0 + 1e-9) & (_rt <= 2.0 + 1e-9))[0]
_close_new = [r for r in tab if r[1] == 'close']
if len(_close_new) != len(_rsel): raise SystemExit('refused: closing rows %d, reference %d' % (len(_close_new), len(_rsel)))
_dp = []; _da = []
for _r, _k in zip(_close_new, _rsel):
    _pn, _Rn = _rel_pose(QRUN0, NAMES, [_r[5][P.JQ[_n]] for _n in NAMES])
    _pr, _Rr = _rel_pose(_REF, _rn, _rq[_k])
    _dp.append(1e3 * float(np.linalg.norm(_pn - _pr))); _da.append(float(np.degrees(np.linalg.norm(Rot.from_matrix(_Rn @ _Rr.T).as_rotvec()))))
stepa_common.check_start(_hand_err_mm)
_hand_track = stepa_common.check_hand_track(_dp, _da)
print('checker: start hand error %.3f mm; closing hand track max %.3f mm, %.3f deg over %d rows' % (_hand_err_mm, _hand_track[0], _hand_track[1], len(_dp)), flush=True)
np.savez(OUT_NPZ, t=np.concatenate([[0.0], T]), q=np.vstack([q_path[:1], q_path]), joint_names=np.array(NAMES),
         base_target_pos=np.zeros(3), base_arrival_pos=np.zeros(3), pelvis_move_s=np.array(1.0))
json.dump(dict(phases=pdesc, names=NAMES, rows=len(tab), pull_end=PULL_END, back_mm=BACK_MM, back_out15=BACK_OUT15, touched=TOUCHED, touch_first=TOUCH_FIRST, depth_mm=DEPTH_OUT, state_sha256=stepa_common.sha256(os.environ['STEPA_STATE'])), open(OUT_JSON, 'w'), indent=1, default=float)
print('wrote', OUT_NPZ, len(tab), 'rows', 'T end', round(float(T[-1]), 3), flush=True)
