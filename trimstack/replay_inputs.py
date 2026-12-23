"""Replay of the insertion continuation (policy side) from recorded per-tick inputs. Nothing is simulated.

usage (from the repository root):
  TRIM_ROOT=<workcell model folder> TRIM_INSERT_CONSTANT_TEMPLATE=<constant path template .npz> \
  /path/to/python -B -m trimstack.replay_inputs INPUTS.npz MODE [OUT.json]

INPUTS.npz: insert_inputs.npz as written by the insert recorder (fields t, joints, rates, gyro, attitude, leg_done, W, pelvis,
  prev_legs, prev_arm, out_legs, out_arm, h_ready, W_src_label, constants).
MODE:
  A  the recorded state (W, pelvis) and the recorded inputs; the simulator truth channel is None (as carry sets it in own mode)
  R  as A, the truth channel returns random numbers (own mode must not read it, so the output must not change)
  N  as A, the truth channel returns NaN (same requirement)
  P  planted reader: the own state adds 1e-6 times a random value (from the replay's own generator, the truth channel is None in P)
     to the pelvis height; the output must change, so the check must flag it
Criterion (A, R, N): out_legs and out_arm from the first row with recorded h_ready = 1 to the end, max abs difference <= 1e-9 Nm,
and recorded h_ready equal to the replayed one on every row.

What this does NOT cover: the carry tick (the code in carry.py that builds the inputs, the IMU integration, the leg_done
computation, the applied-torque bookkeeping and the calls to insert_cont from the simulator loop). The inputs are taken as
recorded, so a change in how carry computes them is not tested here. A separate driver for the carry tick is needed.
The continuation's own state (W, pelvis) is answered from the recording (W is the last cached value, not a per-tick
evaluation), so the state estimator itself is not tested here either.
"""
import os
import sys
import json
import hashlib
from pathlib import Path

import numpy as np

TOL = 1e-9
MODES = ('A', 'R', 'N', 'P')


def recorded_constants(D):
    """The run constants as recorded (insert_inputs.npz 'constants'). Refuses a recording that lacks one of them or
    takes takeover_h other than 1 (the H law this replay builds is the one the run used only for takeover_h = 1)."""
    rec = json.loads(str(D['constants']))
    need = ('ki_att', 'takeover_h', 'hold_s', 'arm_t', 'blend_s')
    missing = [k for k in need if rec.get(k) is None]           # null is an unset value in the recorder, not a constant
    if missing:
        raise ValueError('recorded constants lack %s (null or absent: the run did not set them)' % missing)
    if float(rec['takeover_h']) != 1.0:
        raise ValueError('recording has takeover_h=%s; this replay builds the takeover_h=1 law only' % rec['takeover_h'])
    return dict(ki_att=float(rec['ki_att']), hold_s=float(rec['hold_s']), arm_t=float(rec['arm_t']), blend_s=float(rec['blend_s']))


def read_insert_log(inputs_path):
    """insert_log.json next to the inputs: the recorded insert block (path_sha, cap_s, seated_hold_s, state_mode)."""
    log = os.path.join(os.path.dirname(os.path.abspath(inputs_path)), 'insert_log.json')
    if not os.path.exists(log):
        raise ValueError('no insert_log.json next to the inputs: the recorded values cannot be checked')
    with open(log) as f:
        doc = json.load(f)
    ins = doc.get('insert') or {}
    if ins.get('state_mode') not in (None, 'own'):
        raise ValueError('recording state_mode %r: this replay is the own-state replay only' % ins.get('state_mode'))
    return ins


def check_template_hash(inputs_path, template, ins=None):
    """The template's sha256 must equal the path_sha recorded in insert_log.json (insert.path_sha); refuse otherwise."""
    ins = read_insert_log(inputs_path) if ins is None else ins
    rec_sha = ins.get('path_sha')
    if not rec_sha:
        raise ValueError('insert_log.json has no insert.path_sha')
    got = _sha256(template)
    if got != rec_sha:
        raise ValueError('template sha256 %s does not match the recorded path_sha %s' % (got[:16], rec_sha[:16]))
    return got


def _sha256(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def build_continuation(root, template, state_fn, truth_fn, consts, path_sha, cap_s=60.0, seated_hold_s=3.0):
    """The continuation as carry builds it in own mode (constant arm path, H law from the stand pose), with the run constants."""
    from . import motion, insert_cont as IC, insert_arm as IA, arm_fk, armhold_law as AH, standhold as SH
    from .insert_cont import PATH_JOINTS
    from .unloaded import sonic
    arm = motion._Arm(Path(root))
    m = arm.m
    leg_ids = np.array([int(m.actuator(n).id) for n in sonic.NAMES[:12]])
    kp, kd, lim = IC.arm_gains(m, arm)
    fk = arm_fk.build_arm_model_from_design(root)
    part_kg, part_com = arm_fk.part_scene_json(root)
    wrist_id = m.body('right_wrist_yaw_link').id
    module = IA.ArmInsertion(None, fk, part_kg, part_com, retarget_fn=None, planned=True, part_geom_model=fk)
    IC.BLEND_S = float(consts['blend_s'])                    # read at call time by the smoothstep (insert_cont.py:135)

    def make_balance(t, joints, imu_quat):
        return SH.BalanceHold(m, 'right_wrist_yaw_link', float(os.environ.get('PART_KG', '0.135')), leg_ids, None,
                              request_t=float(t), controller='lqr')
    insert = dict(module=module, arm_delay_s=consts['arm_t'], cap_s=cap_s, seated_hold_s=seated_hold_s,
                  path_sha=path_sha,
                  path_provider=IA.constant_provider(template), require_retarget=False,
                  correction='constant path at the present pose (S0-16a)', state_mode='own',
                  truth=truth_fn, state=state_fn, state_src=lambda: 'own: replay (recorded W and pelvis)',
                  law_build=lambda joints, imu, pxyz, W: AH.build_hold_law(m, module.q, PATH_JOINTS, joints, imu, pxyz, wrist_id,
                                                                           part_kg, W, part_com),
                  h_build=lambda joints, imu, pxyz, W: AH.build_hold_law(
                      m, np.tile(np.asarray(joints, float)[[m.joint(n).qposadr[0] - 7 for n in PATH_JOINTS]], (2, 1)),
                      PATH_JOINTS, joints, imu, pxyz, wrist_id, part_kg, W, part_com, split_prep=True, ki_att=consts['ki_att']))
    cont = IC.Continuation(None, m, leg_ids, make_balance, (kp, kd), lim, IC.leg_limits(m, leg_ids), IC.feet_fn(m),
                           hold_s=consts['hold_s'], log_file=None, move=None, insert=insert)
    return cont, m, leg_ids


def replay(inputs_path, mode, root, template):
    """Returns the comparison dict (see the module docstring for the criterion)."""
    if mode not in MODES:
        raise ValueError('mode must be one of %s (got %r)' % (MODES, mode))
    saved_env = dict(os.environ)
    from . import insert_cont as IC
    saved_blend = IC.BLEND_S
    try:
        return _replay(inputs_path, mode, root, template)
    finally:
        os.environ.clear(); os.environ.update(saved_env)
        IC.BLEND_S = saved_blend


def _replay(inputs_path, mode, root, template):
    rng = np.random.default_rng(12345)
    D = np.load(inputs_path, allow_pickle=False)
    consts = recorded_constants(D)
    ins = read_insert_log(inputs_path)
    path_sha = check_template_hash(inputs_path, template, ins)
    N = D['t'].shape[0]
    T = D['t'][:, 0]
    T0 = float(T[0])

    def idx_of(t):
        return int(round((float(t) - T0) / 0.001))

    def state(t, joints, imu_quat):
        k = idx_of(t)
        if k < 0 or k >= N or abs(float(T[k]) - float(t)) > 1e-9:
            raise RuntimeError('replay time %.6f does not match a recorded row (row %d)' % (t, k))
        if D['W'][k].size != 16 or not np.all(np.isfinite(D['W'][k])):
            raise RuntimeError('replay input missing: recorded W at row %d (t=%.3f) is empty or not finite' % (k, t))
        if D['pelvis'][k].size != 7 or not np.all(np.isfinite(D['pelvis'][k])):
            raise RuntimeError('replay input missing: recorded pelvis at row %d (t=%.3f) is empty or not finite' % (k, t))
        W = D['W'][k].reshape(4, 4).copy()
        p = D['pelvis'][k][:3].copy(); q = D['pelvis'][k][3:7].copy()
        if mode == 'P':
            p = p + np.array([0.0, 0.0, 1e-6 * float(rng.standard_normal())])
        return W, p, q

    def truth(t):
        if mode == 'R':
            return rng.standard_normal((4, 4)), rng.standard_normal(3), rng.standard_normal(4)
        if mode == 'N':
            return np.full((4, 4), np.nan), np.full(3, np.nan), np.full(4, np.nan)
        return None

    cont, m, leg_ids = build_continuation(root, template, state, truth if mode in ('R', 'N') else None, consts, path_sha,
                                          cap_s=float(ins.get('cap_s') or 60.0), seated_hold_s=float(ins.get('seated_hold_s') or 3.0))
    h_rec = D['h_ready'][:, 0]
    k_h = int(np.argmax(h_rec > 0.5)) if np.any(h_rec > 0.5) else N
    legs_rep = np.full((N, 12), np.nan); arm_rep = np.full((N, 8), np.nan); h_rep = np.zeros(N)
    for k in range(N):
        pa = D['prev_arm'][k]
        pa = None if (pa.size == 0 or not np.all(np.isfinite(pa))) else pa.copy()
        out = cont.update(float(T[k]), D['joints'][k].copy(), D['rates'][k].copy(), D['gyro'][k].copy(), D['attitude'][k].copy(),
                          bool(D['leg_done'][k, 0] > 0.5), D['prev_legs'][k].copy(), pa)
        h_rep[k] = float(cont.h_law is not None)
        if out[0] is not None:
            legs_rep[k] = np.asarray(out[0], float)
        if out[1] is not None:
            arm_rep[k] = np.asarray(out[1], float)
    res = dict(mode=mode, rows=int(N), first_h_ready_row=int(k_h))
    bad = {}
    hd = int(np.sum(h_rep != h_rec))                       # h_ready on every row, not only from the first h_ready row
    res['h_ready_mismatch_rows'] = hd
    for name, rep, rec in (('out_legs', legs_rep, D['out_legs']), ('out_arm', arm_rep, D['out_arm'])):
        worst, first, compared = 0.0, None, 0
        for k in range(N):                                 # presence from row 0; values from the first h_ready row
            rec_all_nan = rec[k].size == 0 or bool(np.all(np.isnan(rec[k])))
            rep_all_nan = bool(np.all(np.isnan(rep[k])))
            rec_partial = rec[k].size > 0 and bool(np.any(np.isnan(rec[k]))) and not rec_all_nan
            rep_partial = bool(np.any(np.isnan(rep[k]))) and not rep_all_nan
            if rec_partial or rep_partial or not np.all(np.isfinite(rep[k][~np.isnan(rep[k])])):
                first = first or dict(row=int(k), t=float(T[k]), kind='partial or non-finite output')
                worst = float('inf'); continue
            if rec_all_nan != rep_all_nan:
                first = first or dict(row=int(k), t=float(T[k]), kind='presence')
                worst = float('inf'); continue
            if k < k_h or rec_all_nan:
                continue
            d = np.abs(rep[k] - rec[k]); c = int(np.argmax(d))
            compared += 1
            worst = max(worst, float(d[c]))
            if d[c] > TOL and first is None:
                first = dict(row=int(k), t=float(T[k]), kind='value', column=c, diff=float(d[c]),
                             replay=float(rep[k][c]), recorded=float(rec[k][c]))
        res[name + '_rows_compared'] = compared
        res[name + '_max_abs_diff'] = worst
        res[name + '_first_bad'] = first
        bad[name] = first is not None or compared == 0
        res[name + '_compared_rows_after_h_ready_with_output'] = compared
    res['identical_within_tol'] = bool(not any(bad.values()) and hd == 0 and k_h < N)
    return res


def main(argv):
    if len(argv) < 3:
        print(__doc__); return 2
    root = os.environ.get('TRIM_ROOT'); template = os.environ.get('TRIM_INSERT_CONSTANT_TEMPLATE')
    if not root or not template:
        print('set TRIM_ROOT and TRIM_INSERT_CONSTANT_TEMPLATE'); return 2
    if argv[2] not in MODES:
        print('mode must be one of %s' % (MODES,)); return 2
    res = replay(argv[1], argv[2], root, template)
    print(json.dumps(res, indent=1))
    if len(argv) > 3:
        with open(argv[3], 'w') as f:
            json.dump(res, f, indent=1)
    if argv[2] == 'P':                                     # P must be flagged: a value difference with compared rows and h_ready equal
        flagged = any(res.get(n + '_first_bad') and res[n + '_first_bad'].get('kind') == 'value' for n in ('out_legs', 'out_arm'))
        ok = bool(flagged and res['out_legs_compared_rows_after_h_ready_with_output'] + res['out_arm_compared_rows_after_h_ready_with_output'] > 0
                  and res['h_ready_mismatch_rows'] == 0)
        return 0 if ok else 1
    return 0 if res['identical_within_tol'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
