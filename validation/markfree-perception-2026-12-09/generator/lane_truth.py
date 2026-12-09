"""Lane truth (read-only): in-hand part pose in the grasp_center frame for a pipeline lane run, from close end to the
first `open` tick of order 0 (or the last order-0 tick if the run never opens). Used to set drift thresholds (control
lanes) and to check the drop detector.

Scope: only order_index == 0 (first order) is used, and the part is the order-0 `active_part` (fixed in the trajectory).
Multi-order gh runs are therefore measured for their first order only, matching onboard-score by_order[0].

Per run: close-end hold (last order-0 `close` tick), drift (mm, deg) at the end of orient_payload and insert, and the
hand-relative drop test:
  drop = the part origin is more than DROP_MM from grasp_center at any tick in the window, OR the part touches the floor
  (collisions evaluated with mj_forward at each tick).
Ground truth from onboard-score.json: by_order[0].drop and .stop.
Usage: python -I lane_truth.py <run_dir> [<run_dir> ...]   (prints one JSON line per run)
"""
import sys, json, os
import numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot

DROP_MM = 100.0


def measure(run):
    m = mujoco.MjModel.from_xml_path(run + '/scene.xml')
    d = mujoco.MjData(m)
    tr = np.load(run + '/trajectory.npz', allow_pickle=True)
    q, t = tr['qpos'], tr['time']
    ph = tr['phase'].astype(str)
    oi = tr['order_index']
    ap = tr['active_part'][np.where(oi == 0)[0][0]]
    part = ap if isinstance(ap, str) and ap.startswith('part_') else f'part_{int(ap) + 1:02d}'
    b = m.body(part).id
    g = m.site('grasp_center').id
    floor = m.geom('floor').id
    pg_ = m.geom_bodyid
    o0 = (oi == 0)
    close = np.flatnonzero(o0 & (ph == 'close'))
    if not len(close):
        return dict(run=os.path.basename(run), part=part, no_close=True)
    ce = close[-1]
    opens = np.flatnonzero(o0 & (ph == 'open'))
    o0_idx = np.flatnonzero(o0)
    t_end = opens[0] if len(opens) else o0_idx[-1]
    rel_p = {}; rel_R = {}
    floor_hit = False; floor_tick = None
    for i in range(ce, t_end + 1):
        d.qpos[:] = q[i]
        mujoco.mj_forward(m, d)               # kinematics AND collision (mj_kinematics alone leaves ncon = 0)
        Rg = d.site_xmat[g].reshape(3, 3); pg = d.site_xpos[g]
        rel_p[i] = Rg.T @ (d.xpos[b] - pg); rel_R[i] = Rg.T @ d.xmat[b].reshape(3, 3)
        if not floor_hit:
            for ci in range(d.ncon):
                c = d.contact[ci]
                if (c.geom1 == floor and pg_[c.geom2] == b) or (c.geom2 == floor and pg_[c.geom1] == b):
                    floor_hit = True; floor_tick = i; break
    pc, Rc = rel_p[ce], rel_R[ce]
    drift = {}
    drop_t = None; drop_dist = 0.
    for i in sorted(rel_p):
        dp = 1000 * np.linalg.norm(rel_p[i] - pc)
        da = np.degrees(np.linalg.norm(Rot.from_matrix(Rc.T @ rel_R[i]).as_rotvec()))
        drift[i] = (dp, da)
        dist = 1000 * np.linalg.norm(rel_p[i])
        drop_dist = max(drop_dist, dist)
        if drop_t is None and dist > DROP_MM:
            drop_t = i
    drop = drop_t is not None or floor_hit
    drop_tick = min([x for x in (drop_t, floor_tick) if x is not None], default=None)
    def at_phase(name):
        idx = [i for i in drift if ph[i] == name]
        if not idx:
            return None
        i = max(idx)
        return [round(drift[i][0], 1), round(drift[i][1], 1)]
    per = {}
    for name in np.unique(ph[list(drift)]):
        idx = [i for i in drift if ph[i] == name]
        per[name] = [round(max(drift[i][0] for i in idx), 1), round(max(drift[i][1] for i in idx), 1)]
    score = json.load(open(run + '/onboard-score.json'))
    bo = score.get('by_order', [{}])[0]
    return dict(run=os.path.basename(run.rstrip('/')), part=part, window_end_tick=int(t_end),
                drop=drop, drop_detector=drop, drop_tick=None if drop_tick is None else int(drop_tick),
                drop_phase=None if drop_tick is None else str(ph[drop_tick]), floor_hit=floor_hit,
                max_dist_mm=round(drop_dist, 1), drift_end_orient_mm_deg=at_phase('orient_payload'),
                drift_end_insert_mm_deg=at_phase('insert'), phase_max_drift=per,
                score_drop=bo.get('drop'), score_stop=bo.get('stop'), score_accepted=bo.get('accepted'),
                close_end_part_in_grasp_mm=[round(1000 * v, 1) for v in pc],
                close_end_R_deg=round(float(np.degrees(np.linalg.norm(Rot.from_matrix(Rc).as_rotvec()))), 1))


if __name__ == '__main__':
    for run in sys.argv[1:]:
        try:
            r = measure(run.rstrip('/'))
        except Exception as e:                # a failed measurement is reported, never silently dropped
            r = dict(run=os.path.basename(run.rstrip('/')), error=repr(e))
        print(json.dumps(r), flush=True)
