# Joint-limit squeeze per finger at a recorded run pose (analysis only; reads a run record, writes nothing).
# Env: TRIM_RUN = run folder with scene.xml, trajectory.npz; TRIM_ROOT = workcell root (mesh paths are relative to it).
import os, numpy as np, mujoco
RUN = os.environ['TRIM_RUN']; ROOT = os.environ['TRIM_ROOT']
os.chdir(ROOT)
m = mujoco.MjModel.from_xml_string(open(os.path.join(RUN, 'scene.xml')).read()); d = mujoco.MjData(m)
q = np.load(os.path.join(RUN, 'trajectory.npz'), allow_pickle=True)['final_qpos']; d.qpos[:] = q[:m.nq]; mujoco.mj_forward(m, d)
pb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'part_S25'); com = d.xipos[pb].copy()
groups = {'thumb': ['right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint'],
          'index': ['right_hand_index_0_joint', 'right_hand_index_1_joint']}
lim = {'right_hand_thumb_0_joint': 2.45, 'right_hand_thumb_1_joint': 1.4, 'right_hand_thumb_2_joint': 1.4,
       'right_hand_index_0_joint': 1.4, 'right_hand_index_1_joint': 1.4}   # actuatorfrcrange in scene.xml
for fing, js in groups.items():
    ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in js]
    tau = np.zeros(len(ids)); n_c = 0
    for k in range(d.ncon):
        c = d.contact[k]
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if pb not in (b1, b2): continue
        fb = b2 if b1 == pb else b1
        bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, fb) or ''
        if ('right_hand_' + fing) not in bn: continue
        n = c.frame[:3].copy()
        if np.dot(n, d.xipos[fb] - com) < 0: n = -n        # part -> finger
        n_c += 1
        for i, jid in enumerate(ids):
            tau[i] += np.dot(np.cross(c.pos - d.xanchor[jid], n), d.xaxis[jid])
    s = min(lim[j] / abs(t) for j, t in zip(js, tau) if abs(t) > 1e-9)
    print(fing, 'contacts', n_c, 'torque per 1 N squeeze', dict(zip(js, np.round(tau, 4))), 'max squeeze at limits (N)', round(float(s), 1))
