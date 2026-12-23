"""Builds one constant hold path per H6b walk from the walk's last state row (G6-style keys: joint_names, q, t, posture_names,
posture_values, W) and two planted-fault variants for walk 21 (W shifted 5 mm, posture shifted 5 mrad).
Usage: make_holds.py OUT_DIR   env: TRIM_ROOT (folder with g1_free.xml), STATE_DIR (h6b_sNN.npz files), REL_LOWER (npz with joint_names)."""
import sys, os, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
OUT = sys.argv[1]; os.makedirs(OUT, exist_ok=True)
m = mj.MjModel.from_xml_path(os.environ['TRIM_ROOT'] + '/g1_free.xml'); d = mj.MjData(m)
names = [str(n) for n in np.load(os.environ['REL_LOWER'], allow_pickle=True)['joint_names']]
wrist = m.body('right_wrist_yaw_link').id; part = m.body('part_S15').id
for s in ['21', '22', '23', '24', '25', '26']:
    S = np.load(os.path.join(os.environ['STATE_DIR'], 'h6b_s%s.npz' % s), allow_pickle=True); q = np.asarray(S['qpos'], float)[-1]
    d.qpos[:] = q; mj.mj_kinematics(m, d)
    Rw = d.xmat[wrist].reshape(3, 3); Rp = d.xmat[part].reshape(3, 3)
    W = np.r_[Rw.T @ (d.xpos[part] - d.xpos[wrist]), Rot.from_matrix(Rw.T @ Rp).as_quat()[[3, 0, 1, 2]]]
    vals = np.array([q[m.joint(n).qposadr[0]] for n in names])
    base = dict(joint_names=np.array(names), t=np.array([0.0, 1.5]), q=np.vstack([vals, vals]),
                posture_names=np.array(names), posture_values=vals, W=W)
    np.savez(os.path.join(OUT, 'hold_s%s.npz' % s), **base)
    if s == '21':
        np.savez(os.path.join(OUT, 'hold_s21_badW.npz'), **dict(base, W=W + np.r_[0.005, 0, 0, 0, 0, 0, 0]))
        np.savez(os.path.join(OUT, 'hold_s21_badposture.npz'), **dict(base, posture_values=vals + np.r_[0.005, np.zeros(len(vals) - 1)]))
print('written', sorted(os.listdir(OUT)))
