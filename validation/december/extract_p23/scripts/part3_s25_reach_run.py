"""Reachability of offline S25 grips from the start posture of a whole-robot run (UNREVIEWED; offline IK; read-only; no file removal).
Each grip is given as the wrist pose in the part frame (from the offline grip, computed at part pull 0.22). The part is placed at the test pull
(env REACH_PULL, default 0 = its settled slot pose, where the test begins), the wrist target is the part-frame grip transformed to that pose, and IK starts from the
run's start posture (all joints, stance included). Reports residual position (mm) and orientation (deg) errors, the minimum arm joint margin (rad), clamped joints,
and reach_ok = IK converged with position <1 mm, orientation <0.5 deg and margin >= 0.05 rad (1e-9 tolerance).
Usage: part3_s25_reach_run.py RUN_TRAJ.npz GRIPS.json OUT.json (GRIPS.json: list of dict(label, wrist, R) at pull 0.22, world frame)."""
import sys, os, json
import numpy as np
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [os.path.realpath(a) if a.endswith(('.json', '.npz')) else a for a in sys.argv]
TRAJ, GRIPS, OUT = ARGS[1], ARGS[2], ARGS[3]
_root = os.path.abspath(os.environ.get('TRIM_ROOT', ''))
if _root and os.path.commonpath([os.path.realpath(OUT), os.path.realpath(_root)]) == os.path.realpath(_root): raise SystemExit('refused: output inside TRIM_ROOT')
_saved = sys.argv; sys.argv = ['x', 'none', OUT]
_c = {'__file__': os.path.join(HERE, 'part3_regrip_closing.py')}
exec(compile(open(_c['__file__']).read(), 'closing', 'exec'), _c)
sys.argv = _saved
P = _c['P']; import mujoco as mj
M = P.M; D = P.D
P.JMARGIN = float(os.environ.get('HOLD_JMARGIN', '0.05'))   # solver joint margin: the required 0.05 rad (module global)
S = P.SETTLED['S25']
tr = np.load(TRAJ, allow_pickle=True); q_run = np.asarray(tr['qpos'][0], float).copy()
wrist = M.body('right_wrist_yaw_link').id
names = [mj.mj_id2name(M, mj.mjtObj.mjOBJ_JOINT, j) for j in range(M.njnt)]
arm = [j for j, n in enumerate(names) if n and (n.startswith('waist') or n.startswith('right_shoulder') or n.startswith('right_elbow') or n.startswith('right_wrist'))]
def part_pose(p):
    Rp = Rot.from_quat([S['quat_wxyz'][1], S['quat_wxyz'][2], S['quat_wxyz'][3], S['quat_wxyz'][0]]).as_matrix()
    return np.array(S['pos'], float) + np.array([-p, 0.0, 0.0]), Rp
grips = json.load(open(GRIPS))
out = []
for g in grips:
    W = np.array(g['wrist']); R = np.array(g['R'])
    p_part22, R_part = part_pose(0.22)
    p0, _ = part_pose(float(os.environ.get('REACH_PULL', '0.0')))
    H_rel_t = R_part.T @ (W - p_part22); H_rel_R = R_part.T @ R             # grip in the part frame
    W0 = p0 + R_part @ H_rel_t; R0 = R_part @ H_rel_R                     # grip at the test pull (REACH_PULL, default 0)
    D.qpos[:] = q_run; D.qpos[P.JQ['part_S25_free']:P.JQ['part_S25_free'] + 3] = p0
    D.qpos[P.JQ['part_S25_free'] + 3:P.JQ['part_S25_free'] + 7] = S['quat_wxyz']
    mj.mj_forward(M, D)
    q, ok = P.ik(q_run.copy(), W0, R0)
    D.qpos[:] = q; mj.mj_forward(M, D)
    pw = D.xpos[wrist].copy(); Rw = D.xmat[wrist].reshape(3, 3)
    pos_err = float(np.linalg.norm(pw - W0) * 1e3); ang_err = float(np.degrees(Rot.from_matrix(Rw @ R0.T).magnitude()))
    marg = {names[j]: float(min(q[M.jnt_qposadr[j]] - M.jnt_range[j][0], M.jnt_range[j][1] - q[M.jnt_qposadr[j]])) for j in arm if M.jnt_limited[j]}
    mmin = min(marg.values()); worst = min(marg, key=marg.get)
    clamped = [n for n, v in marg.items() if v < 1e-6]
    out.append(dict(label=g.get('label'), test_pull=float(os.environ.get('REACH_PULL', '0.0')), joint_margin_req=P.JMARGIN, ik_flag=bool(ok), pos_err_mm=round(pos_err, 3), ang_err_deg=round(ang_err, 3), min_joint_margin_rad=round(mmin, 4),
                    worst_joint=worst, clamped_joints=clamped, reach_ok=bool(ok and pos_err < 1.0 and ang_err < 0.5 and mmin >= 0.05 - 1e-9), wrist_at_test_pull=[round(x, 4) for x in W0.tolist()], run_start_pelvis=[round(x, 4) for x in q_run[:3].tolist()]))
    print(out[-1], flush=True)
json.dump(out, open(OUT, 'w'), indent=1, default=float)
