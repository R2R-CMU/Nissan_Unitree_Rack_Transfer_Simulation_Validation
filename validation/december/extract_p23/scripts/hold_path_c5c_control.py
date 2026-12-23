"""Hand-only control against recording 5c (UNREVIEWED; simulation; read-only inputs; writes only the output JSON).
Start: trajectory row at 26.96 s (equal to the first row of the 5c reference; checked). Everything that is not a hand joint or a part
free joint (pelvis, legs, waist, arm) follows the recorded 5c qpos (linear interpolation, prescribed, velocity by finite difference;
pelvis velocity zero). Hand joints: bench law torque = qfrc_bias + kp (q_start + off - q) - kd qdot, off = (G tau_rec - bias_start)/kp,
kp 5.0, kd 0.5, tau_rec = recorded hand actuator torque at 26.96 s (bus ctrl by actuator name). G = squeeze multiplier (1.0 = recording).
Parts: free (the held part is part_S15). Impratio 50. Slip = wrist-frame displacement of the part from its start; slip_deg = rotation
of the part relative to the wrist. Compared with the 5c reference per 10 ms over the reference span.
Usage: hold_path_c5c_control.py OUT_JSON [G] [SECONDS]"""
import sys, json, time
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as Rot
OUT = sys.argv[1]; G = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0; SECS = float(sys.argv[3]) if len(sys.argv) > 3 else 19.49
import os
ROOT = os.environ['C5C_ROOT']; RUN = os.environ['C5C_RUN']; REF = os.environ['C5C_REF']   # read-only inputs: model folder, recording run folder, reference file
ARMATURE = os.environ.get('C5C_ARMATURE') == '1'   # 1: prescribed dofs (pelvis, legs, waist, arm) get armature 1e6 so gravity cannot move them
T0 = 26.96; PART = 'part_S15'
M = mj.MjModel.from_xml_path(ROOT + '/g1_free.xml'); M.opt.impratio = 50; D = mj.MjData(M)
bus = np.load(RUN + '/bus.npz', allow_pickle=True); dt_bus = float(bus['dt']); ctrl = np.asarray(bus['ctrl'])
aj = [M.joint(M.actuator_trnid[i][0]).name for i in range(M.nu)]
traj = np.load(RUN + '/trajectory.npz', allow_pickle=True); i0 = int(np.argmin(abs(traj['time'] - T0))); q0 = np.asarray(traj['qpos'][i0], float).copy()
ref = np.load(REF, allow_pickle=True); qref = np.asarray(ref['qpos'], float); tref = np.asarray(ref['t'], float)
slip_ref = np.asarray(ref['slip_mm'], float); sdeg_ref = np.asarray(ref['slip_deg'], float)
start_diff = float(np.max(np.abs(q0 - qref[0])))
D.qpos[:] = q0; mj.mj_forward(M, D)
hand_act = [i for i in range(M.nu) if 'hand' in aj[i]]
hand_j = [int(M.actuator_trnid[i][0]) for i in hand_act]
hand_dof = np.array([int(M.jnt_dofadr[j]) for j in hand_j]); hand_qa = np.array([int(M.jnt_qposadr[j]) for j in hand_j])
tau_rec = np.array([float(ctrl[int(round(T0 / dt_bus)), i]) for i in hand_act])
bias0 = D.qfrc_bias[hand_dof].copy(); KP, KD = 5.0, 0.5
off = (G * tau_rec - bias0) / KP; q_hand0 = q0[hand_qa].copy()
# prescribed: every joint that is not a hand joint and not a part free joint
hand_set = set(hand_j); pres_q = []; pres_d = []; pres_joints = []; free_qa = []; free_da = []
for j in range(M.njnt):
    n = M.joint(j).name
    if j in hand_set or n.startswith('part_'): continue
    qa = int(M.jnt_qposadr[j]); da = int(M.jnt_dofadr[j]); typ = int(M.jnt_type[j])
    if typ == 0:
        free_qa += list(range(qa, qa + 7)); free_da += list(range(da, da + 6))
    else:
        pres_q.append(qa); pres_d.append(da)
    pres_joints.append(n)
pres_q = np.array(pres_q); pres_d = np.array(pres_d); free_qa = np.array(free_qa); free_da = np.array(free_da)
ALLQ = np.r_[pres_q, free_qa]
if ARMATURE: M.dof_armature[np.r_[pres_d, free_da]] = 1e6
part = M.body(PART).id; wrist = M.body('right_wrist_yaw_link').id
def pose_rel():
    Rw = D.xmat[wrist].reshape(3, 3); rel = Rw.T @ (D.xpos[part] - D.xpos[wrist]); Rp = Rw.T @ D.xmat[part].reshape(3, 3)
    return rel, Rp
rel0, Rp0 = pose_rel()
part_vz_dof = int(M.jnt_dofadr[M.joint('part_S15_free').id]) + 2
vz_start = float(D.qvel[part_vz_dof])
def free_vel(i, fr):
    """Floating base velocity from finite differences of the reference (linear in world, angular in body frame)."""
    qa = free_qa[:7]
    v = np.zeros(6)
    v[:3] = (qref[i + 1, qa[:3]] - qref[i, qa[:3]]) / dt_ref
    qi = Rot.from_quat([qref[i, qa[4]], qref[i, qa[5]], qref[i, qa[6]], qref[i, qa[3]]])
    qn = Rot.from_quat([qref[i + 1, qa[4]], qref[i + 1, qa[5]], qref[i + 1, qa[6]], qref[i + 1, qa[3]]])
    v[3:] = (qi.inv() * qn).as_rotvec() / dt_ref
    return v
steps = int(round(SECS / M.opt.timestep)); t_start = time.time()
rec_t = []; rec_slip = []; rec_deg = []
dt_ref = float(tref[1] - tref[0])
for k in range(steps + 1):
    t = k * M.opt.timestep
    f = t / dt_ref; i = min(int(f), len(tref) - 2); fr = f - i
    D.qpos[ALLQ] = (1 - fr) * qref[i, ALLQ] + fr * qref[i + 1, ALLQ]
    D.qvel[pres_d] = (qref[i + 1, pres_q] - qref[i, pres_q]) / dt_ref
    D.qvel[free_da] = free_vel(i, fr)
    mj.mj_forward(M, D)
    if k % 10 == 0:
        rel, Rp = pose_rel()
        rec_t.append(t); rec_slip.append(float(np.linalg.norm(rel - rel0) * 1e3))
        rec_deg.append(float(Rot.from_matrix(Rp0.T @ Rp).magnitude() * 180.0 / np.pi))
    if k == steps or t >= tref[-1] - 1e-9: break
    tau_h = D.qfrc_bias[hand_dof] + KP * (q_hand0 + off - D.qpos[hand_qa]) - KD * D.qvel[hand_dof]
    D.qfrc_applied[:] = 0.0
    D.qfrc_applied[hand_dof] = tau_h
    mj.mj_step(M, D)
wall = time.time() - t_start
rt = np.array(rec_t); rs = np.array(rec_slip); rd = np.array(rec_deg)
m = rt <= min(SECS, tref[-1]) + 1e-9
ref_idx = np.round(rt[m] / 0.01).astype(int); ref_idx = np.clip(ref_idx, 0, len(slip_ref) - 1)
dslip = np.abs(rs[m] - slip_ref[ref_idx]); ddeg = np.abs(rd[m] - sdeg_ref[ref_idx])
res = dict(armature=ARMATURE, part_vz_start=vz_start, part_vz_end=float(D.qvel[part_vz_dof]), part_acc_z_mean_m_s2=(float(D.qvel[part_vz_dof]) - vz_start) / max(float(rt[m][-1]), 1e-9), G=G, seconds=float(rt[m][-1]), wall_s=wall, sim_s_per_wall_s=float(rt[m][-1] / wall), start_diff_vs_ref=start_diff,
           tau_rec_hand={n: float(v) for n, v in zip([aj[i] for i in hand_act], tau_rec)}, bias0=[float(x) for x in bias0],
           max_abs_slip_diff_mm=float(dslip.max()), max_abs_deg_diff=float(ddeg.max()), mean_abs_slip_diff_mm=float(dslip.mean()),
           slip_end_mm=float(rs[m][-1]), slip_ref_end_mm=float(slip_ref[ref_idx[-1]]), slip_rate_sim_mm_s=float(np.polyfit(rt[m], rs[m], 1)[0]),
           slip_rate_ref_mm_s=float(np.polyfit(tref[:len(slip_ref)], slip_ref, 1)[0]),
           pass_within_1mm_0p5deg=bool(dslip.max() <= 1.0 and ddeg.max() <= 0.5),
           t=rt[m].tolist(), slip=rs[m].tolist(), deg=rd[m].tolist(), ref_slip=slip_ref[ref_idx].tolist(), ref_deg=sdeg_ref[ref_idx].tolist())
json.dump(res, open(OUT, 'w'), indent=0, default=float)
print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in res.items() if k not in ('t', 'slip', 'deg', 'ref_slip', 'ref_deg', 'tau_rec_hand', 'bias0')}, flush=True)
