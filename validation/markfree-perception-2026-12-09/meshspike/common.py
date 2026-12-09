"""Shared helpers: scene paths, recorded start state, robot hold gains, metrics."""
import numpy as np, mujoco

SCENE_DIR = '/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-posture3-gh-1373938591-head-wrist-rgbd-shipment'
TRAJ = SCENE_DIR + '/trajectory.npz'
SHELF_TOP = 0.873          # source_cell08_shelf top (0.8675 + 0.0055)
NCONMAX = 720              # WarpStepper default: max(256, 48 * 15 workpieces)
NJMAX = 1920               # WarpStepper default: max(768, 128 * 15 workpieces)
DT = 0.004
HALF = int(round(0.5 / DT))  # 0.5 s in samples
SIM_SECONDS = 2.0
STEPS = int(round(SIM_SECONDS / DT))  # 500


def hold_gains(joint_name):
    """Gains from onboard_control.py (hands, wrist, waist, other). Legs use the 330/9 default (approximation)."""
    if '_hand_' in joint_name:
        return 4.2, 0.052
    if 'wrist' in joint_name:
        return 140.0, 3.5
    if 'waist' in joint_name:
        return 420.0, 13.0
    return 330.0, 9.0


def initial_qpos(m, traj, mesh_pose=False):
    """Recorded robot/part qpos at the first frame of the part_08 order.
    For mesh variants the part_08 free joint is set to the body pose in the XML (qpos0)."""
    q = traj['qpos'][0].copy()
    if mesh_pose:
        j = m.joint('part_08_free')
        a = j.qposadr[0]
        q[a:a + 7] = m.qpos0[a:a + 7]
    return q


def actuator_arrays(m):
    qadr, dadr, kp, kd, names = [], [], [], [], []
    for i in range(m.nu):
        jid = m.actuator_trnid[i, 0]
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, jid)
        qadr.append(m.jnt_qposadr[jid]); dadr.append(m.jnt_dofadr[jid])
        g = hold_gains(name); kp.append(g[0]); kd.append(g[1]); names.append(name)
    return (np.array(qadr, np.int32), np.array(dadr, np.int32), np.array(kp, np.float32),
            np.array(kd, np.float32), names)


def quat_angle_deg(q0, q1):
    d = abs(float(np.dot(q0, q1)) / (np.linalg.norm(q0) * np.linalg.norm(q1)))
    return float(np.degrees(2 * np.arccos(min(1.0, d))))


def part_metrics(qpos_hist, qvel_end, j_adr, v_adr):
    p0 = qpos_hist[0][j_adr:j_adr + 7]
    out = {}
    for label, idx in (('at_1s', len(qpos_hist) // 2), ('at_end', len(qpos_hist) - 1)):
        p = qpos_hist[idx][j_adr:j_adr + 7]
        out[f'drift_{label}_from_start_mm'] = round(float(np.linalg.norm(p[:3] - p0[:3]) * 1000), 2)
        out[f'rot_{label}_from_start_deg'] = round(quat_angle_deg(p0[3:], p[3:]), 3)
    p1 = qpos_hist[len(qpos_hist) // 2][j_adr:j_adr + 7]
    p2 = qpos_hist[-1][j_adr:j_adr + 7]
    out['drift_last_1s_mm'] = round(float(np.linalg.norm(p2[:3] - p1[:3]) * 1000), 3)
    out['rot_last_1s_deg'] = round(quat_angle_deg(p1[3:], p2[3:]), 3)
    out['end_pos'] = [round(float(x), 4) for x in p2[:3]]
    out['end_quat'] = [round(float(x), 4) for x in p2[3:]]
    out['end_lin_vel_max_mps'] = round(float(np.abs(qvel_end[v_adr:v_adr + 3]).max()), 5)
    out['end_ang_vel_max_radps'] = round(float(np.abs(qvel_end[v_adr + 3:v_adr + 6]).max()), 5)
    return out


def rest_time(Q, V, jadr, vadr, tol=1e-3):
    """First time after which every later sample has |linear vel| and |angular vel| below tol (SI units).
    Returns None if the part never comes to rest within the record. Also returns the peak
    linear speed after the first 0.2 s (bounce / jitter indicator)."""
    V = np.asarray(V)
    speed = np.maximum(np.abs(V[:, vadr:vadr + 6]).max(axis=1), 0.0)
    moving = speed >= tol
    if not moving.any():
        return 0.0, 0.0
    last = np.where(moving)[0][-1]
    t_rest = (last + 2) * DT if last + 1 < len(speed) else None
    post = np.abs(V[int(0.2 / DT):, vadr:vadr + 3]).max() if len(V) > int(0.2 / DT) else None
    return (round(t_rest, 3) if t_rest is not None else None), (round(float(post), 5) if post is not None else None)
