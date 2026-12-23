"""Shared pieces of the S25 step A checks (23 Dec). Read-only helpers; no file writes.

State: the only start state is the settled state file (qpos, qvel, leg torque of the last row of a 3 s
settling run). load_state() refuses when the file is missing or not finite; nothing is defaulted.

Verdict: criteria() evaluates the step A limits on a bench record (a dict of arrays as saved by the bench)
and returns one value and one pass flag per criterion, so that each can be shown to pass and to fail.
"""
import hashlib, os
import numpy as np
from scipy.spatial.transform import Rotation as Rot

def load_state(path=None):
    p = path or os.environ.get('STEPA_STATE')
    if not p: raise SystemExit('refused: no settled state (STEPA_STATE unset)')
    if not os.path.isfile(p): raise SystemExit('refused: settled state missing: %s' % p)
    z = np.load(p)
    out = {k: np.asarray(z[k], float).copy() for k in ('qpos', 'qvel', 'tau')}
    for k, v in out.items():
        if not np.all(np.isfinite(v)): raise SystemExit('refused: non-finite %s in settled state' % k)
    return out

def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''): h.update(block)
    return h.hexdigest()

def _at(t, tt):
    return int(np.argmax(t >= tt - 1e-9))

def criteria(o, t_close=None, t_open=None, t_pull0=None, t_pull1=None, t_end=None):
    """o: bench record dict (arrays per 10 ms). Times are bench time (path time + T_P0).
    Returns {name: (value, limit_text, passed_bool)}. Missing keys are reported as FAIL, not skipped,
    except the closed-hand and pull items, which exist only when their window is inside the run."""
    t = np.asarray(o['t'], float)
    res = {}
    pe = np.linalg.norm(np.asarray(o['pel_err_mm']), axis=1); ae = np.linalg.norm(np.asarray(o['att_err_deg']), axis=1)
    res['L9_body_pelvis_mm'] = (float(pe.max()), '<= 3 mm', bool(pe.max() <= 3.0))
    res['L9_body_att_deg'] = (float(ae.max()), '<= 0.5 deg', bool(ae.max() <= 0.5))
    res['L13_robot_rack_N'] = (float(np.max(o['robot_rack_N'])), '= 0 N', bool(np.max(o['robot_rack_N']) == 0.0))
    if 'robot_self' in o: res['L15_robot_self_count'] = (int(np.max(o['robot_self'])), '= 0 (arm, torso, left arm; hand-hand excluded)', bool(np.max(o['robot_self']) == 0))
    if 'robot_other' in o: res['L15_robot_other_count'] = (int(np.max(o['robot_other'])), '= 0 (robot to neighbour part or to floor, not feet)', bool(np.max(o['robot_other']) == 0))
    if 'part_other' in o: res['L15_part_other_count'] = (int(np.max(o['part_other'])), '= 0 (part to anything but shelf and right hand)', bool(np.max(o['part_other']) == 0))
    fm = np.asarray(o['foot_move_mm'], float); fz = np.asarray(o['fz'], float)
    k = t >= 0.0095            # from the second record on (the first record is before the first step)
    res['feet_move_mm'] = (float(fm[k].max()), '< 3 mm', bool(fm[k].max() < 3.0))
    res['feet_load_min_N'] = (float(fz[k].min()), '> 50 N each foot', bool(fz[k].min() > 50.0))
    if t_close is not None and t_open is not None:
        w = (t >= t_close - 1e-9) & (t <= t_open + 1e-9)
        sm = float(np.nanmax(np.asarray(o['slip_win_mm'])[w])); sd = float(np.nanmax(np.asarray(o['slip_win_deg'])[w]))
        res['L14_slip_mm'] = (sm, '<= 5 mm (wrist frame, closing end to opening start)', bool(sm <= 5.0))
        res['L14_slip_deg'] = (sd, '<= 3 deg (wrist frame)', bool(sd <= 3.0))
    if t_pull0 is not None and t_pull1 is not None and t[-1] >= t_pull1 - 1e-9:
        pp = np.asarray(o['part_pos'], float); pq = np.asarray(o['part_quat'], float)
        a, b = _at(t, t_pull0), _at(t, t_pull1)
        trav = float(np.linalg.norm(pp[b] - pp[a])) * 1e3
        res['L12_part_travel_mm'] = (trav, '90 mm within 10 mm (pull window)', bool(abs(trav - 90.0) <= 10.0))
        ang = float(np.degrees((Rot.from_quat(pq[a][[1, 2, 3, 0]]).inv() * Rot.from_quat(pq[b][[1, 2, 3, 0]])).magnitude()))
        res['L12_part_turn_deg'] = (ang, '< 3 deg (pull window)', bool(ang < 3.0))
    if t_open is not None and t[-1] >= t_open - 1e-9:
        # part must stay put from the opening to the end of the run: largest shift and turn relative to the opening instant
        pp = np.asarray(o['part_pos'], float); pq = np.asarray(o['part_quat'], float)
        a = _at(t, t_open); w = t >= t_open - 1e-9
        dev = float(np.max(np.linalg.norm(pp[w] - pp[a], axis=1))) * 1e3
        r0 = Rot.from_quat(pq[a][[1, 2, 3, 0]])
        turn = float(np.max(np.degrees((r0.inv() * Rot.from_quat(pq[w][:, [1, 2, 3, 0]])).magnitude())))
        res['L16_part_drag_max_mm'] = (dev, '<= 5 mm (largest shift from the opening instant to the end of run)', bool(dev <= 5.0))
        res['L16_part_turn_max_deg'] = (turn, '<= 3 deg (same window)', bool(turn <= 3.0))
    if t_end is not None and t[-1] >= t_end - 1e-9:
        pp = np.asarray(o['part_pos'], float); a = _at(t, t_end - 1.0); w = t >= t_end - 1.0 - 1e-9
        mv = float(np.max(np.linalg.norm(pp[w] - pp[a], axis=1))) * 1e3
        res['L11_part_last_1s_mm'] = (mv, '< 2 mm (largest shift within the last 1 s)', bool(mv < 2.0))
    return res

def verdict(res):
    return all(v[2] for v in res.values())
