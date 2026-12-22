"""Release exit case (one case per process). Usage: opening_exit_matrix.py CASE VARIANT B DY DZ DYAW DPITCH RAW_DIR OUT_DIR
Registered procedure (see TOLERANCE_NOTES case matrix): placement at B mm (drop_scn3 registered set-up), 1.0 s hold; optional
in-hand offset (hand frame: y, z in mm; yaw, pitch in deg) applied to the part pose, then 1.0 s hold; opening route b (thumb_0
first over 0.15 s, thumb_1 and thumb_2 over the next 0.15 s, other fingers to POST over 0.3 s); V1 exit at 0.3 s, V2 1.0 s rest
then exit; exit = best of the 18 (direction [-0.846, 0.136, 0.515], 5 deg about world X over the path) until 30 mm clear of
rack and kit, 50 mm/s, IK of the right arm; 0.5 s hold; placement evaluator on the final 0.5 s window. Scratch-derived; the
full log goes to RAW_DIR, the summary to OUT_DIR. Helper chain: escape2.py -> escape_free.py -> drop_scn3.py -> drop_scn2.py."""
import json, sys, os
ARGS = sys.argv[1:]
CASE, VARIANT, B = ARGS[0], ARGS[1], int(ARGS[2])
DY, DZ, DYAW, DPITCH = (float(x) for x in ARGS[3:7])
RAW_DIR, OUT_DIR = ARGS[7], ARGS[8]
exec(open('escape2.py').read().split('\ndef main():')[0])
from trimstack import insert_bench as IB
from trimstack.place_eval import score
from trimstack.job import ROOT
SLOTS0 = IB.dest_slots(ROOT)
cm_all = (M.geom_contype | M.geom_conaffinity) != 0
HAND_SET = set(int(g) for g in HANDG if M.body(M.geom_bodyid[g]).name != 'right_elbow_link')
PART_SET = set(int(g) for g in PARTG)
RACK_SET = set(int(g) for g in range(M.ngeom) if (M.geom(g).name or '').startswith('target') and cm_all[g])
KIT_SET = set(int(g) for g in range(M.ngeom) if cm_all[g] and g not in PART_SET and g not in HAND_SET and g not in RACK_SET
              and (M.body(M.geom_bodyid[g]).name.startswith('source') or M.body(M.geom_bodyid[g]).name.startswith('part_S')))
D_EXIT = np.array([-0.846, 0.136, 0.515]); AX = np.array([1.0, 0, 0]); ANG = 5.0
RACKT = {k: v['rack_translation_mm'] for k, v in json.load(open('retreat_first.json')).items()}
set_rack_t(np.array(RACKT[str(B)], float) * 1e-3)
mj.mj_setState(M, D, np.load('drop_scn2_state.npy'), SPEC); mj.mj_forward(M, D)
for s in range(1000): ctrl(D, TGT.copy(), LAST_CMD[FI], LAST_FF[FI])
if (DY, DZ, DYAW, DPITCH) != (0.0, 0.0, 0.0, 0.0):
    Th = wrist_T(D); Tp = part_T(D); inh = np.linalg.inv(Th) @ Tp
    Toff = np.eye(4); Toff[:3, 3] = [0.0, DY * 1e-3, DZ * 1e-3]
    Toff[:3, :3] = Rot.from_euler('zy', [np.radians(DYAW), np.radians(DPITCH)]).as_matrix()
    Tn = Th @ inh @ Toff
    q = Rot.from_matrix(Tn[:3, :3]).as_quat()
    D.qpos[TC.PART_ADR:TC.PART_ADR + 3] = Tn[:3, 3]; D.qpos[TC.PART_ADR + 3:TC.PART_ADR + 7] = [q[3], q[0], q[1], q[2]]
    D.qvel[FREE_DOF:FREE_DOF + 6] = 0; mj.mj_forward(M, D)
    for s in range(1000): ctrl(D, TGT.copy(), LAST_CMD[FI], LAST_FF[FI])
pre_open_part = part_T(D).copy(); cmd0 = LAST_CMD[FI].copy()
POSTF = np.array(POST, float)
LO = np.array([float(M.jnt_range[[jj for jj in range(M.njnt) if M.jnt_qposadr[jj] == QA[FI][i]][0]][0]) for i in range(7)])
TGT_F = POSTF.copy(); TGT_F[0], TGT_F[1], TGT_F[2] = LO[0], LO[1], LO[2]
def contacts(Dx):
    hand = []; rk = []; kt = []; fr = np.zeros(6); hr = []; hk = []
    for c in range(Dx.ncon):
        con = Dx.contact[c]; g1, g2 = int(con.geom1), int(con.geom2)
        mj.mj_contactForce(M, Dx, c, fr)
        if (g1 in PART_SET) != (g2 in PART_SET):
            o = g2 if g1 in PART_SET else g1
            if o in HAND_SET: hand.append((M.geom(o).name or str(o), float(fr[0]), M.body(M.geom_bodyid[o]).name))
            elif o in RACK_SET: rk.append((M.geom(o).name or str(o), float(fr[0])))
            elif o in KIT_SET: kt.append((M.geom(o).name or str(o), float(fr[0])))
        elif (g1 in HAND_SET and (g2 in RACK_SET or g2 in KIT_SET)) or (g2 in HAND_SET and (g1 in RACK_SET or g1 in KIT_SET)):
            hr.append(float(fr[0]))
    return hand, rk, kt, hr
def tilt_vs(T, ref): return float(np.degrees(np.linalg.norm(Rot.from_matrix(T[:3, :3] @ ref[:3, :3].T).as_rotvec())))
def cmd_route(t):
    c = cmd0 + (POSTF - cmd0) * min(max(t / 0.3, 0.0), 1.0)
    f0 = min(max(t / 0.15, 0.0), 1.0); f12 = min(max((t - 0.15) / 0.15, 0.0), 1.0)
    c[0] = cmd0[0] + (TGT_F[0] - cmd0[0]) * f0; c[1] = cmd0[1] + (TGT_F[1] - cmd0[1]) * f12; c[2] = cmd0[2] + (TGT_F[2] - cmd0[2]) * f12
    return c
log = []; T_now = 0.0
body_max = {}; body_last = {}; rack_max = 0.0; kit_max = 0.0; route_rack_max = 0.0; route_body_max = {}
def seg(n, cmd_fn, arm_fn, tag, exit_mode=False, L=0.0, pW0=None, R0=None):
    global T_now, rack_max, kit_max, route_rack_max
    prev = part_T(D).copy(); start = part_T(D).copy(); peak = 0.0; wrist_err = 0.0
    for k in range(n):
        if arm_fn is None: tgt = arm_q_hold
        else: tgt = arm_fn(k)
        ctrl(D, tgt, cmd_fn((k + 1) * 1e-3), LAST_FF[FI]); T_now += 1e-3
        peak = max(peak, float(np.abs(D.qvel[DOF[RA]]).max()))
        h, rk, kt, hr = contacts(D)
        for name, f, body in h:
            body_max[body] = max(body_max.get(body, 0.0), abs(f))
            if not exit_mode: route_body_max[body] = max(route_body_max.get(body, 0.0), abs(f))
            body_last[body] = T_now
        rk_f = max([abs(x[1]) for x in rk] + [0.0]); kt_f = max([abs(x[1]) for x in kt] + [0.0])
        rack_max = max(rack_max, rk_f); kit_max = max(kit_max, kt_f)
        if not exit_mode: route_rack_max = max(route_rack_max, rk_f)
        if (k + 1) % 20 == 0:
            T = part_T(D)
            log.append(dict(t=round(T_now, 3), seg=tag, disp_pre_open_mm=round(float(np.linalg.norm(T[:3, 3] - pre_open_part[:3, 3]) * 1e3), 3),
                            tilt_pre_open_deg=round(tilt_vs(T, pre_open_part), 3), disp_start_mm=round(float(np.linalg.norm(T[:3, 3] - start[:3, 3]) * 1e3), 3),
                            rot_start_deg=round(tilt_vs(T, start), 3), z_mm=round(float(T[2, 3] * 1e3), 2),
                            hand=[(x[0], round(x[1], 3), x[2]) for x in h], rack=[(x[0], round(x[1], 3)) for x in rk], kit=[(x[0], round(x[1], 3)) for x in kt]))
    return peak
arm_q_hold = D.qpos[QA].copy()
seg(300, cmd_route, None, 'route')
if VARIANT == 'V2': seg(1000, lambda k: TGT_F, None, 'rest_1s')
exit_start = part_T(D).copy()
pW0 = wrist_T(D)[:3, 3].copy(); R0 = wrist_T(D)[:3, :3].copy()
bp_, bm_, pW_ = hand_base()
L_exit = None
for s in np.arange(0, 201, 2.0):
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(AX * np.radians(ANG) * (s / 200.0)).as_matrix(); T[:3, 3] = D_EXIT * s * 1e-3
    set_hand(T, bp_, bm_, pW_)
    if clearance(OBS_RK, cut=0.035)[0] * 1e3 >= 30.0: L_exit = float(s); break
set_hand(np.eye(4), bp_, bm_, pW_)
def pose_at(s_mm):
    Tt = np.eye(4); Tt[:3, :3] = Rot.from_rotvec(AX * np.radians(ANG) * (s_mm / 200.0)).as_matrix() @ R0
    Tt[:3, 3] = pW0 + D_EXIT * s_mm * 1e-3; return Tt
T_exit = max(L_exit / 50.0, 0.5); n_exit = int(round(T_exit / 1e-3))
wrist_err = [0.0]
def arm_exit(k):
    s = min((k + 1) / n_exit * L_exit, L_exit)
    Tt = pose_at(s); q = ik_arm(D.qpos[QA].copy(), Tt, iters=3)
    tgt = D.qpos[QA].copy(); tgt[RA] = q[RA]
    wrist_err[0] = max(wrist_err[0], float(np.linalg.norm(wrist_T(D)[:3, 3] - Tt[:3, 3])) * 1e3)
    return tgt
peak_exit = seg(n_exit, lambda k: TGT_F, arm_exit, 'exit', exit_mode=True)
final_T_hold = None
end_arm = D.qpos[QA].copy()
hist = []
for k in range(500):
    ctrl(D, end_arm, TGT_F, LAST_FF[FI]); T_now += 1e-3
    T = part_T(D); q = Rot.from_matrix(T[:3, :3]).as_quat(); hist.append(np.r_[T[:3, 3], q[3], q[0], q[1], q[2]])
final_T = part_T(D).copy()
h, rk, kt, hr = contacts(D)
final_clear = clearance(OBS_RK, cut=0.035)[0] * 1e3
W = []
for g in sorted(g for g in PARTG if cm_all[g]):
    da = M.geom_dataid[g]
    if da < 0: continue
    va, nv = M.mesh_vertadr[da], M.mesh_vertnum[da]
    W.append(M.mesh_vert[va:va + nv] @ D.geom_xmat[g].reshape(3, 3).T + D.geom_xpos[g])
W = np.vstack(W); verts = (W - final_T[:3, 3]) @ final_T[:3, :3]
Tr = np.array(RACKT[str(B)], float) * 1e-3
slots = {}
for k_, v in SLOTS0.items():
    vv = dict(v); vv['pos'] = [v['pos'][0] + Tr[0], v['pos'][1] + Tr[1], v['pos'][2] + Tr[2]]; vv['floor_m'] = v['floor_m'] + Tr[2]; slots[k_] = vv
sc = score(verts, np.linspace(0.0, 0.5, len(hist)), np.array(hist), slots['D01'], list(slots.values()), robot_touching=(len(h) > 0), warnings=0)
exit_disp = max([x['disp_start_mm'] for x in log if x['seg'] == 'exit'] + [0.0])
exit_rot = max([x['rot_start_deg'] for x in log if x['seg'] == 'exit'] + [0.0])
exit_hand_body = {}
summary = dict(case=CASE, variant=VARIANT, b_mm=B, offset_hand_frame=dict(dy_mm=DY, dz_mm=DZ, dyaw_deg=DYAW, dpitch_deg=DPITCH),
    route_hand_max_N_per_body=route_body_max, route_rack_max_N=round(route_rack_max, 3), exit_length_mm=L_exit, exit_time_s=round(T_exit, 3),
    peak_arm_joint_speed_rad_s=round(peak_exit, 3), hand_max_N_per_body_all_steps=body_max, rack_max_N_all_steps=round(rack_max, 3),
    kit_max_N_all_steps=round(kit_max, 3), wrist_track_err_max_mm=round(wrist_err[0], 3), final_clearance_rack_kit_mm=round(final_clear, 2),
    exit_disp_mm_vs_exit_start=round(exit_disp, 3), exit_rot_deg_vs_exit_start=round(exit_rot, 3),
    criterion_force_le_1N=bool(max(body_max.values() or [0.0]) <= 1.0), criterion_disp_le_5mm=bool(exit_disp <= 5.0), criterion_rot_le_2deg=bool(exit_rot <= 2.0),
    pre_opening_to_final_disp_mm=round(float(np.linalg.norm(final_T[:3, 3] - pre_open_part[:3, 3]) * 1e3), 2),
    pre_opening_to_final_tilt_deg=round(tilt_vs(final_T, pre_open_part), 2), final_hand_contacts=len(h),
    placement=dict(placed=sc['placed'], failed=sc['failed'], inside=sc['inside'], stable=sc['stable'], partner=sc['partner_side_clear'], mouth_mm=sc['mouth_setback_mm'], lean=sc['lean_side']))
os.makedirs(RAW_DIR, exist_ok=True); os.makedirs(OUT_DIR, exist_ok=True)
json.dump(dict(summary=summary, log=log), open(os.path.join(RAW_DIR, f'{CASE}.json'), 'w'), default=str)
json.dump(summary, open(os.path.join(OUT_DIR, f'{CASE}.json'), 'w'), indent=1, default=str)
print(CASE, json.dumps(summary, default=str)[:600], flush=True)
