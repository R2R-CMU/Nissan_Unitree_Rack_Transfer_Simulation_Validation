"""Hand/forearm clearance to the rack along enter (mj_forward on recorded qpos, no dynamics).

For each run: the enter tick where the index pad (pad_index) first reaches x >= XCUT (default 0.20 m, world),
and the min signed distance from right-arm bodies to source/target cart and staging geoms at that tick and at
the enter start. Usage: python -I -B clearance_enter.py <run_dir> [xcut]
"""
import os, sys, json
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from replay_contacts import load, body_name, clearance_at, is_rack

ARM = ('right_hand_thumb_0_link', 'right_hand_thumb_1_link', 'right_hand_thumb_2_link', 'right_hand_middle_0_link',
       'right_hand_middle_1_link', 'right_hand_index_0_link', 'right_hand_index_1_link', 'right_wrist_yaw_link',
       'right_wrist_pitch_link', 'right_wrist_roll_link', 'right_elbow_link', 'right_shoulder_yaw_link')


def run(run_dir, xcut=0.20):
    m, tr = load(run_dir)
    d = mujoco.MjData(m)
    idx = np.where(tr['phase'] == 'enter')[0]
    pad = m.geom('pad_index').id if 'pad_index' in [m.geom(g).name for g in range(m.ngeom)] else None
    res = dict(run=os.path.basename(run_dir), part=str(tr['active_part'][idx[0]]), enter_t0=round(float(tr['time'][idx[0]]), 2))
    ticks = {'enter_start': idx[0]}
    for k in idx:
        d.qpos[:] = tr['qpos'][k]; d.qvel[:] = 0; mujoco.mj_forward(m, d)
        if d.geom_xpos[pad][0] >= xcut:
            ticks['pad_x_cut'] = k; break
    else:
        ticks['pad_x_cut'] = None
    for label, k in ticks.items():
        if k is None:
            res[label] = None; continue
        cl = clearance_at(m, d, tr['qpos'][k], set(ARM), is_rack, cut=0.03) if True else {}
        d.qpos[:] = tr['qpos'][k]; d.qvel[:] = 0; mujoco.mj_forward(m, d)
        cl = clearance_at(m, d, tr['qpos'][k], set(ARM), is_rack, cut=0.03)
        mins = sorted(cl.items(), key=lambda kv: kv[1]['dist'])[:3]
        res[label] = dict(t=round(float(tr['time'][k]), 2), base_x=round(float(tr['qpos'][k][0]), 3),
                          pad_index=[round(float(v), 3) for v in d.geom_xpos[pad]],
                          min_clear=[dict(robot=a, geom=c, dist=round(v['dist'], 4)) for (a, _, c), v in mins])
    return res


if __name__ == '__main__':
    xcut = float(sys.argv[2]) if len(sys.argv) > 2 else 0.20
    print(json.dumps(run(sys.argv[1], xcut)))
