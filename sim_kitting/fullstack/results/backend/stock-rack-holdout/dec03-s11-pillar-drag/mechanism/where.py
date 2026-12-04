"""Scorer-side failure map: for every attempted part, where did it end up and in which phase was it lost.
Ground truth from trajectory.npz (evaluation only; never seen by the controller).
Usage: PYTHONPATH=<gh tree> python where.py <out.json> <run folder>..."""
import json, sys, os, collections
from multiprocessing import Pool
import numpy as np, mujoco
from sim_kitting.fullstack import compact_cell as C

CELLS = {st: np.array([C.world(st, C.cell(st, i)) for i in range(15)]) for st in ('source', 'target')}

def nearest(st, p):
    d = np.linalg.norm(CELLS[st][:, :2] - p[:2], axis=1) + 2 * np.abs(CELLS[st][:, 2] - p[2])
    i = int(np.argmin(d)); return i + 1, float(d[i])

def one(f):
    sc = json.load(open(f + '/onboard-score.json'))
    t = np.load(f + '/trajectory.npz', allow_pickle=True)
    m = mujoco.MjModel.from_xml_path(f + '/scene.xml'); d = mujoco.MjData(m)
    q = t['qpos']; ph = np.array([str(v) for v in t['phase']]); oi = t['order_index']; ap = np.array([str(v) for v in t['active_part']])
    hand = m.body('right_wrist_yaw_link').id
    adr = {m.body(m.jnt_bodyid[j]).name: int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j] == 0}
    out = []
    for n, o in enumerate(sc['by_order']):
        row = dict(run=os.path.basename(f), n=n, source=o['source'], destination=o['destination'], family=o['family'],
                   attempted=o['attempted'], accepted=o['accepted'], drop=o['drop'], stop=o['stop'],
                   pocket=o.get('in_assigned_pocket'), help=bool(o.get('robot_requested_help') or o.get('operator_intervention')),
                   pos_mm=o.get('position_error_mm'), ang=o.get('angular_error_deg'))
        idx = np.where(oi == n)[0]
        if not o['attempted'] or not len(idx):
            out.append(row); continue
        names = collections.Counter(ap[idx]); part = names.most_common(1)[0][0]; a = adr[part]
        # final resting place of this part at the end of the whole run
        pf = q[-1, a:a + 3]
        if pf[2] < .25: where = 'floor'
        else:
            ds = np.linalg.norm(pf[:2] - C.ORIGIN['source'][:2]); dt = np.linalg.norm(pf[:2] - C.ORIGIN['target'][:2])
            st = 'source' if ds < dt else 'target'; slot, err = nearest(st, pf)
            where = '%s_rack_slot%02d%s' % (st, slot, '' if err < .12 else '_off')
        # phase at which it separated from the hand for the last time (sampled)
        sub = idx[::4]; dist = []
        for i in sub:
            d.qpos[:] = q[i]; mujoco.mj_kinematics(m, d)
            dist.append(np.linalg.norm(d.xpos[hand] - q[i, a:a + 3]))
        dist = np.array(dist); held = dist < .22
        lost_phase = None; lost_t = None
        if held.any():
            last = np.where(held)[0][-1]
            k = sub[min(last + 1, len(sub) - 1)]
            lost_phase = ph[sub[last]]; lost_t = float(t['time'][k])
        # free fall: fastest downward speed of the part during this order
        z = q[idx, a + 2]; tt = t['time'][idx]
        vz = np.diff(z) / np.maximum(np.diff(tt), 1e-6)
        fall = None
        if len(vz) and vz.min() < -1.0:
            j = int(np.argmin(vz)); fall = ph[idx[j]]
        row.update(part=part, final=where, final_xyz=[round(float(x), 3) for x in pf], ever_held=bool(held.any()),
                   lost_phase=lost_phase, fall_phase=fall, phases=sorted(set(ph[idx])))
        out.append(row)
    return out

if __name__ == '__main__':
    runs = sys.argv[2:]
    with Pool(4) as p: rows = sum(p.map(one, runs), [])
    json.dump(rows, open(sys.argv[1], 'w'), indent=0)
    print(len(rows), 'rows')
