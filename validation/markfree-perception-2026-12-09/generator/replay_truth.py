"""Pure replay calibration (v5): one pipeline lane's own robot-bus commands (lag 1, all 43 actuators on the plant PD, the
non-arm robot kinematic from the recording) run through close -> lift -> extract -> carry -> orient_payload -> preinsert
-> insert -> lower in the lane's OWN scene.xml. Measures the part in the grasp_center frame at every tick.

The question it answers: does the rig reproduce the pipeline's own outcome when it is given the pipeline's own commands?
If it does not, a grasp-agnostic driver cannot reproduce the generated pillar drops in the rig, and the gate is not reached.

Drop (hand-relative): |part origin - grasp_center| in the grasp_center frame > DROP_MM, or floor contact, at any tick from
close end to the first `open` tick. Drift: max over the phase of (|dp| mm, |dR| deg) relative to the close-end hold.

Usage: python -I replay_truth.py <lane_run_dir> [...]   -> one JSON line per run.
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for _v in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot
import arm_rig

DROP_MM = 100.0
PHASES_ALL = ('reach_pre', 'enter', 'reach', 'close', 'lift', 'extract', 'carry', 'orient_payload', 'preinsert',
              'insert', 'lower')


def run_replay(run, phases=PHASES_ALL, start='reach_pre', end=None):
    """start: 'reach_pre' (full replay from the start of the reach) or 'close' (reset to the recorded state at the
    last close tick and replay from there, the held-phase discriminating test). end: last phase name to replay to
    (default: the end of `phases`)."""
    arm_rig.RUN = run
    rig = arm_rig.ArmRig(tick_order=0)
    tr, bus = rig.tr, rig.bus
    ph = tr['phase'].astype(str)
    idx = np.where((tr['order_index'] == 0) & np.isin(ph, phases))[0]
    lo, hi = idx[0], idx[-1]
    if end is not None:
        hi = np.where((tr['order_index'] == 0) & (ph == end))[0][-1]
    if start == 'close':
        lo = np.where((tr['order_index'] == 0) & (ph == 'close'))[0][-1]
    # the first `open` tick ends the held window
    opens = np.where((tr['order_index'] == 0) & (ph == 'open'))[0]
    hi_hold = opens[0] if len(opens) else hi
    q, v = tr['qpos'], tr['qvel']
    rig._reset(q[lo], v[lo])
    n = int(round(.02 / arm_rig.DT))
    D, M = rig.D, rig.M
    pb, site = rig.pbody, rig.site
    rows = {}
    floor_g = M.geom('floor').id
    part_g = M.geom_bodyid == pb
    ce = np.where((tr['order_index'] == 0) & (ph == 'close'))[0][-1]
    rec_tick = []
    floor_ticks = []
    if lo == ce:                       # close-start mode: the hold row is the reset state (after mj_forward in _reset)
        Rs0 = D.site_xmat[site].reshape(3, 3)
        Rp0 = D.xmat[pb].reshape(3, 3)
        rows[ce] = (Rs0.T @ (D.xpos[pb] - D.site_xpos[site]), Rs0.T @ Rp0, D.site_xpos[site].copy(),
                    D.xpos[pb].copy(), str(ph[ce]))
    for i in range(lo + 1, hi + 1):
        tgt = bus['command'][i - 1]; kp = bus['kp'][i - 1]; kd = bus['kd'][i - 1]
        for s in range(n):
            a = (s + 1) / n
            kq = (1 - a) * q[i - 1, rig.kin_q] + a * q[i, rig.kin_q]
            kv = v[i, rig.kin_v]
            rig._substep_all(tgt, kp, kd, kq, kv)
        if i >= ce:
            for ci in range(D.ncon):
                c = D.contact[ci]
                if (c.geom1 == floor_g and part_g[c.geom2]) or (c.geom2 == floor_g and part_g[c.geom1]):
                    floor_ticks.append(i); break
            Rs = D.site_xmat[site].reshape(3, 3); ps = D.site_xpos[site].copy()
            Rp = D.xmat[pb].reshape(3, 3); pp = D.xpos[pb].copy()
            rows[i] = (Rs.T @ (pp - ps), Rs.T @ Rp, ps, pp, ph[i])
    if ce not in rows:
        return dict(run=os.path.basename(run.rstrip('/')), error='no close')
    p_c, R_c = rows[ce][0], rows[ce][1]
    # floor contact is checked on the final substep state only through the contact list at each tick (cheap check here)
    drop_t = None; maxd = 0.; per = {}
    seq = []
    for i in sorted(rows):
        if i > hi_hold:
            break
        p, R, ps, pp, name = rows[i][:5]
        dp = 1000 * np.linalg.norm(p - p_c)
        da = np.degrees(np.linalg.norm(Rot.from_matrix(R_c.T @ R).as_rotvec()))
        dist = 1000 * np.linalg.norm(p)
        maxd = max(maxd, dist)
        if drop_t is None and dist > DROP_MM:
            drop_t = (i, name, round(dist, 1))
        pm = per.setdefault(name, [0., 0.])
        pm[0] = max(pm[0], dp); pm[1] = max(pm[1], da)
    turn_end = [round(x, 1) for x in per.get('orient_payload', [None, None])] if 'orient_payload' in per else None
    # the rig's own end-of-phase values (last tick of each phase, not the max)
    def end_of(name):
        ks = [i for i in rows if ph[i] == name and i <= hi_hold]
        if not ks:
            return None
        i = max(ks); p, R = rows[i][0], rows[i][1]
        return [round(1000 * float(np.linalg.norm(p - p_c)), 1),
                round(float(np.degrees(np.linalg.norm(Rot.from_matrix(R_c.T @ R).as_rotvec()))), 1)]
    floor_tick = None if not floor_ticks else int(floor_ticks[0])
    drop_any = (drop_t is not None) or (floor_tick is not None)
    out = dict(run=os.path.basename(run.rstrip('/')), part=rig.part, start=start, end=end or phases[-1],
               floor_contact_tick=floor_tick,
               drop=drop_any, drop_tick=None if drop_t is None else int(drop_t[0]),
               drop_phase=None if drop_t is None else drop_t[1], drop_dist_mm=None if drop_t is None else drop_t[2],
               max_dist_mm=round(maxd, 1), end_turn_mm_deg=end_of('orient_payload'),
               end_insert_mm_deg=end_of('insert'), end_preinsert_mm_deg=end_of('preinsert'),
               phase_max=per and {k: [round(a, 1), round(b, 1)] for k, (a, b) in per.items()},
               close_end_part_in_grasp_mm=[round(1000 * x, 1) for x in p_c],
               close_end_rot_deg=round(float(np.degrees(np.linalg.norm(Rot.from_matrix(R_c).as_rotvec()))), 1))
    return out


if __name__ == '__main__':
    start = os.environ.get('REPLAY_START', 'reach_pre'); end = os.environ.get('REPLAY_END') or None
    for run in sys.argv[1:]:
        try:
            r = run_replay(run.rstrip('/'), start=start, end=end)
        except Exception as e:           # report, don't hide: a failed replay is a finding
            r = dict(run=os.path.basename(run.rstrip('/')), error=repr(e))
        print(json.dumps(r), flush=True)
