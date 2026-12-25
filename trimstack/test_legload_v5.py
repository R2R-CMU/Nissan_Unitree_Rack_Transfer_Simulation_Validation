"""Tests of the leg-load odometry L2 (file: test_legload_v5.py, to be committed under this name; the v1/v2/v3/v4 drafts are not committed).
Run from the worktree root:  PYTHONPATH=. python -B -m trimstack.test_legload_v5 [WALK_FOLDER]
Exit code 1 if any test fails. The walk check (a) runs only with a folder argument; without one the last line says so.

(d) LegLoad on bent legs (knee 0.6, hip pitch -0.3, ankle pitch -0.3 rad), three blocks: block 2 with the left hip roll 0.1 rad,
    block 3 with 0.15 rad. Checks: (1) the loads of legload.py agree with an independent lstsq solve within 0.1 N at blocks 2 and 3
    (catches torque ignored and a flipped load sign); (2) the position after block 3 equals the expected sum of the two increments,
    expected from direct kinematics and the lstsq load (catches argmax to argmin, y dropped, y flipped and a stale prevF).
    A planted rule (smaller-load foot) must differ from the expected by more than 1 mm, or the test is blind.
(f) real odometry: a bare LocoSkill (no SONIC network) through the real _odometry and the leg-load hook.
    The leg-load position is set off the program position first (x +0.012, y -0.0376), so that a delta rule, a write ignored,
    or an overwrite of both components give different results.
    (f1) absolute re-anchor of y to 0.030 with anchor reset (as navigation.py 2344, 2542, 2593 do): L2 y = 0.030, L2 x keeps its offset.
    (f2) planted 50 mm: y written 50 mm more than in (f1): L2 y moves by exactly 50 mm relative to (f1), equal to the program.
(a) recorded walk: block-wise run through LegLoad, offline row convention, 6.51 mm at the lat_hold end (walk folder argument).
(e) switch: subprocess check of TRIM_LEG_LOAD unset, 0, 1, 2, 3 and 1 with TRIM_DEST_ODO=1.

Fault cases of the ring, the refused blocks and the published y: test_legload_gate.py. Mission.step and the record at the carry end need the whole-walk replay with TRIM_LEG_LOAD=1."""
import json
import math
import os
import subprocess
import sys
import types

import numpy as np
import mujoco as mj

ROOT = os.environ['TRIM_ROOT']   # workcell folder, read only
FAILED = []


def _check(name, ok):
    print(('PASS ' if ok else 'FAIL ') + name, flush=True)
    if not ok:
        FAILED.append(name)
    return bool(ok)


def _model():
    return mj.MjModel.from_xml_path(ROOT + '/approach.xml')


def _q43(m, values):
    """A 43-vector of actuator-order joint values from {joint_name: value}."""
    q = np.zeros(43)
    for name, v in values.items():
        i = [k for k in range(43) if m.joint(int(m.actuator_trnid[k, 0])).name == name][0]
        q[i] = v
    return q


def _direct_feet(m, d, quat, q43):
    d.qpos[:] = m.qpos0; d.qpos[3:7] = quat
    for i in range(43):
        d.qpos[int(m.jnt_qposadr[int(m.actuator_trnid[i, 0])])] = q43[i]
    mj.mj_kinematics(m, d)
    return np.array([d.xpos[m.body('left_ankle_roll_link').id], d.xpos[m.body('right_ankle_roll_link').id]])


def _direct_loads(m, d, quat, q43, tau12):
    """Independent solve: lstsq on J^T w = g - tau for each ankle (6 leg joints)."""
    d.qpos[:] = m.qpos0; d.qpos[3:7] = quat
    for i in range(43):
        d.qpos[int(m.jnt_qposadr[int(m.actuator_trnid[i, 0])])] = q43[i]
    d.qvel[:] = 0.
    mj.mj_forward(m, d)
    g = d.qfrc_bias.copy()
    out = {}
    for s, leg, body in (('L', range(0, 6), 'left_ankle_roll_link'), ('R', range(6, 12), 'right_ankle_roll_link')):
        cols = [int(m.jnt_dofadr[int(m.actuator_trnid[i, 0])]) for i in leg]
        jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
        mj.mj_jacBody(m, d, jp, jr, m.body(body).id)
        J = np.vstack([jp[:, cols], jr[:, cols]])
        r = g[cols] - tau12[list(leg)]
        w = np.linalg.lstsq(J.T, r, rcond=None)[0]
        out[s] = max(0.0, float(w[2]))
    return out


BENT = {'left_knee_joint': 0.6, 'right_knee_joint': 0.6, 'left_hip_pitch_joint': -0.3, 'right_hip_pitch_joint': -0.3,
        'left_ankle_pitch_joint': -0.3, 'right_ankle_pitch_joint': -0.3}


def t_d_bent_legs():
    from trimstack.legload import LegLoad
    m = _model(); d = mj.MjData(m)
    L = LegLoad(m); L.reset(np.zeros(2))
    quat = np.array([1., 0., 0., 0.])
    tau = np.zeros(12); tau[[0, 3, 6, 9]] = [5., -5., 2., -2.]
    qa = _q43(m, BENT)
    qb = qa + _q43(m, {'left_hip_roll_joint': 0.10})
    qc = qa + _q43(m, {'left_hip_roll_joint': 0.15})
    blocks = [qa, qb, qc]
    expected = np.zeros(2); planted = np.zeros(2)
    ok_loads = True; worst = 0.0
    F_prev = _direct_feet(m, d, quat, blocks[0])
    L.update(quat, blocks[0], tau)
    for q in blocks[1:]:
        F = _direct_feet(m, d, quat, q)
        Fz = _direct_loads(m, d, quat, q, tau)
        mine = L._loads(quat, q, tau)
        dl = max(abs(mine['L'] - Fz['L']), abs(mine['R'] - Fz['R']))
        worst = max(worst, dl); ok_loads = ok_loads and dl < 0.1
        s = 0 if Fz['L'] >= Fz['R'] else 1
        expected += -(F[s, :2] - F_prev[s, :2])
        planted += -(F[1 - s, :2] - F_prev[1 - s, :2])
        F_prev = F
        L.update(quat, q, tau)
    got = L.p.copy()
    ok_val = np.allclose(got, expected, atol=1e-9)
    detects = np.abs(planted - expected).max() > 1e-3
    return _check('(d) bent legs, 3 blocks: loads agree with lstsq (worst %.4f N); position %s expected %s; planted rule differs by %.4f m'
                  % (worst, np.round(got, 6).tolist(), np.round(expected, 6).tolist(), np.abs(planted - expected).max()),
                  ok_loads and ok_val and detects)


def _leg_module():
    """Switch the leg load on for this process (the module reads the env at import); LegLoad is imported on demand."""
    import trimstack.locomotion as LM
    if not LM.LEG_LOAD_ON:
        from trimstack.legload import LegLoad
        LM.LegLoad = LegLoad
        LM.LEG_LOAD_ON = True
    return LM


def _bare_skill(m, LM):
    """A LocoSkill without SONIC: only the attributes that _odometry and the leg-load hook use."""
    sk = object.__new__(LM.LocoSkill)
    sk.m = m; sk.kin = mj.MjData(m); sk.data = types.SimpleNamespace(qpos=np.zeros(50), qvel=np.zeros(49))
    sk.feet = np.array([m.body('left_ankle_roll_link').id, m.body('right_ankle_roll_link').id])
    sk.soles = np.isin(m.geom_bodyid, sk.feet) & (m.geom_type == mj.mjtGeom.mjGEOM_SPHERE)
    sk.quat = np.array([1., 0., 0., 0.]); sk.p = np.zeros(2); sk.stance = None; sk.anchor = None; sk.height = 0.
    sk._leg_written = None
    sk.leg_load = LM.LegLoad(m)
    return sk


def _run_reanchor(write_to):
    """Block 1; then the leg-load position is set off the program's (x +0.012, y -0.0376); then the program writes y = write_to with
    anchor = None (navigation.py 2344, 2542, 2593 do this); block 2 runs the real _odometry. Returns (L2 p, program p)."""
    LM = _leg_module()
    m = _model()
    sk = _bare_skill(m, LM)
    # standing on bent legs, 200 N left and 140 N right, and 20 new commands for each block: straight legs (load almost 0) and old commands are refused since step c
    tau = np.zeros(43); tau[:12] = [-2.4, -.43, .21, -16.71, -.15, 0., -3.05, .32, -.16, -11.39, -.15, 0.]
    q = np.zeros(43); q[[0, 6]], q[[3, 9]], q[[4, 10]] = -.3, .6, -.3
    sk.leg_load.reset(sk.p)
    for _ in range(20):
        sk.leg_load.ring_push(tau)
    sk._odometry(q)                                   # block 1
    sk.leg_load.p = sk.p + np.array([0.012, -0.0376])  # L2 off the program position before the write
    sk.p[1] = write_to; sk.anchor = None               # the program's outside write
    for _ in range(20):
        sk.leg_load.ring_push(tau)
    sk._odometry(q)                                   # block 2: the hook sees the write
    return sk.leg_load.p.copy(), sk.p.copy()


def t_f1_absolute_reanchor():
    lp, pp = _run_reanchor(0.030)
    ok = abs(lp[1] - 0.030) < 1e-9 and abs(lp[0] - 0.012) < 1e-9 and abs(pp[1] - 0.030) < 1e-9
    return _check('(f1) absolute re-anchor to y = 0.030: L2 y %.6f (program %.6f), L2 x keeps its offset %.6f'
                  % (lp[1], pp[1], lp[0]), ok)


def t_f2_planted_50mm():
    base, _ = _run_reanchor(0.030)
    lp, pp = _run_reanchor(0.030 + 0.050)
    moved = lp[1] - base[1]
    return _check('(f2) planted 50 mm: L2 y moves by %.6f m (program moved by %.6f m)' % (moved, pp[1] - 0.030),
                  abs(moved - 0.050) < 1e-9 and abs(lp[1] - pp[1]) < 1e-9)


def _fwd_of(quat):
    R = np.zeros(9); mj.mju_quat2Mat(R, quat); R = R.reshape(3, 3); return R[:2, 0].copy()


def _yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def t_a_walk(folder):
    """Block-wise run through LegLoad, offline row convention, 6.51 mm at the lat_hold end (v15A walk; for nostep 71 see the log)."""
    if folder is None:
        print('SKIP (a): no walk folder given (not run)')
        return True
    from trimstack.legload import LegLoad
    bus = np.load(folder + '/bus.npz')['sensors']; ctrl = np.load(folder + '/bus.npz')['ctrl']
    trj = np.load(folder + '/trajectory.npz', allow_pickle=True); tt = trj['time']; qq = trj['qpos']
    legs = json.load(open(folder + '/transit_legs.json'))
    lat = [l for l in legs if l['kind'] == 'lat_hold'][-1]; t_end = lat['t_end']; t_st = t_end - lat['duration_s']
    m = _model(); L = LegLoad(m)
    n = int(round((t_end + 0.2) / 0.02))
    q = np.array([1., 0., 0., 0.]); kf = int(round(19.5 / 0.02)); Q = [q.copy()]
    for k in range(n):
        for w in bus[20 * k:20 * k + 20, 86:89]:
            mj.mju_quatIntegrate(q, w, .001)
        Q.append(q.copy())
    Pend = {}
    for k in range(n):
        if k == kf:
            L.reset(np.zeros(2))
        for c in ctrl[20 * k:20 * k + 20]:
            L.ring_push(c)
        if k < kf:
            continue
        L.update(Q[k + 1], bus[20 * k + 19, 0:43], L.block_torque())
        Pend[k] = L.p.copy()
    ke = int(round(t_end / 0.02)) - 1; ks = int(round(t_st / 0.02)) - 1
    fwd = _fwd_of(Q[ke + 1]); lvec = np.array([-fwd[1], fwd[0]])
    kte = int(np.argmin(np.abs(tt - t_end))); kts = int(np.argmin(np.abs(tt - t_st)))
    qe = qq[kte, 3:7]; fT = np.array([np.cos(_yaw_of(qe)), np.sin(_yaw_of(qe))]); lT = np.array([-fT[1], fT[0]])
    truth = float((qq[kte, 0:2] - qq[kts, 0:2]) @ lT)
    err = 1e3 * (float((Pend[ke] - Pend[ks]) @ lvec) - truth)
    print('    (a) %s: error at lat_hold end %.2f mm' % (folder.split('/')[-1], err))
    return _check('(a) recorded walk: within 0.1 mm of 6.51 mm (offline convention)', abs(err - 6.51) < 0.1)


def t_e_switch():
    code = "import trimstack.locomotion as L\nprint('LOADED' if L.LEG_LOAD_ON else 'OFF')\n"
    cases = [({}, 0, 'OFF'), ({'TRIM_LEG_LOAD': '0'}, 0, 'OFF'), ({'TRIM_LEG_LOAD': '1'}, 0, 'LOADED'),
             ({'TRIM_LEG_LOAD': '2'}, 1, None), ({'TRIM_LEG_LOAD': '3'}, 1, None),
             ({'TRIM_LEG_LOAD': '1', 'TRIM_DEST_ODO': '1'}, 1, None)]
    ok = True
    for extra, want_rc, want_out in cases:
        env = dict(os.environ); env.pop('TRIM_LEG_LOAD', None); env.pop('TRIM_DEST_ODO', None); env.update(extra); env['PYTHONPATH'] = '.'
        r = subprocess.run([sys.executable, '-B', '-c', code], env=env, capture_output=True, text=True, timeout=300)
        good = (r.returncode == 0) if want_rc == 0 else (r.returncode != 0)
        if want_out is not None:
            good = good and r.stdout.strip().endswith(want_out)
        ok = ok and good
        print('    switch %s -> rc %d' % (extra, r.returncode))
    return _check('(e) switch: unset/0 off, 1 loaded, 2, 3 and TRIM_DEST_ODO=1 combination refused', ok)


if __name__ == '__main__':
    folder = sys.argv[1] if len(sys.argv) > 1 else None
    t_d_bent_legs()
    t_f1_absolute_reanchor()
    t_f2_planted_50mm()
    t_a_walk(folder)
    t_e_switch()
    if FAILED:
        print('SOME FAILED: ' + '; '.join(FAILED)); sys.exit(1)
    print('ALL PASS' + ('' if folder else ' (walk check (a) not run: no folder)'))
    sys.exit(0)
