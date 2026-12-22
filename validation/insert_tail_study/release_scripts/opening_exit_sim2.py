"""Contact simulation v2 (coordinator points 1 to 4). b = 3 mm, registered placement and hold (drop_scn3). Opening route b
(thumb_0 first, 0 to 0.15 s; thumb_1 and thumb_2 0.15 to 0.3 s; other fingers to POST over 0.3 s). Variant V1: exit starts at 0.3 s.
Variant V2: 1.0 s rest after the route, then exit. Exit: best of the 18 (direction [-0.846, 0.136, 0.515], rotation 5 deg about
world X over the path), wrist driven by arm IK over the FULL path until the hand is 30 mm clear of rack and kit (path length
from geometry), speed 50 mm/s (peak joint speed checked against 1 rad/s). Then 0.5 s hold with the hand outside. Logs every 20 ms:
part pose, tilt and displacement against the pre-opening pose, linear speed, contacts per geom (hand, rack, kit). Criteria:
hand force on the part <= 1 N, part displacement <= 5 mm, rotation <= 2 deg during the exit (relative to the exit start); then
placement evaluator on the 0.5 s final window. Scratch; not committed."""
import json, sys
VARIANT_ARG = sys.argv[1] if len(sys.argv) > 1 else "V1"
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
VARIANT = VARIANT_ARG
b = 3
Tr = np.array(RACKT[str(b)], float) * 1e-3
set_rack_t(Tr)
mj.mj_setState(M, D, np.load('drop_scn2_state.npy'), SPEC); mj.mj_forward(M, D)
for s in range(1000): ctrl(D, TGT.copy(), LAST_CMD[FI], LAST_FF[FI])
pre_open_part = part_T(D).copy(); cmd0 = LAST_CMD[FI].copy()
POSTF = np.array(POST, float)
LO = np.array([float(M.jnt_range[[jj for jj in range(M.njnt) if M.jnt_qposadr[jj] == QA[FI][i]][0]][0]) for i in range(7)])
TGT_F = POSTF.copy(); TGT_F[0], TGT_F[1], TGT_F[2] = LO[0], LO[1], LO[2]
def contacts(Dx):
    hand = []; rk = []; kt = []; fr = np.zeros(6); hr = []; hk = []
    for c in range(Dx.ncon):
        con = Dx.contact[c]
        g1, g2 = int(con.geom1), int(con.geom2)
        mj.mj_contactForce(M, Dx, c, fr)
        if (g1 in PART_SET) != (g2 in PART_SET):
            o = g2 if g1 in PART_SET else g1
            if o in HAND_SET: hand.append((M.geom(o).name or str(o), round(float(fr[0]), 3)))
            elif o in RACK_SET: rk.append((M.geom(o).name or str(o), round(float(fr[0]), 3)))
            elif o in KIT_SET: kt.append((M.geom(o).name or str(o), round(float(fr[0]), 3)))
        elif (g1 in HAND_SET and (g2 in RACK_SET or g2 in KIT_SET)) or (g2 in HAND_SET and (g1 in RACK_SET or g1 in KIT_SET)):
            h_, o_ = (g1, g2) if g1 in HAND_SET else (g2, g1)
            (hr if o_ in RACK_SET else hk).append((M.geom(h_).name or str(h_), float(fr[0]), float(con.dist * 1e3)))
    return hand, rk, kt, hr, hk
def tilt_vs(T, ref):
    return float(np.degrees(np.linalg.norm(Rot.from_matrix(T[:3, :3] @ ref[:3, :3].T).as_rotvec())))
def cmd_route(t):
    c = cmd0 + (POSTF - cmd0) * min(max(t / 0.3, 0.0), 1.0)
    f0 = min(max(t / 0.15, 0.0), 1.0); f12 = min(max((t - 0.15) / 0.15, 0.0), 1.0)
    c[0] = cmd0[0] + (TGT_F[0] - cmd0[0]) * f0
    c[1] = cmd0[1] + (TGT_F[1] - cmd0[1]) * f12
    c[2] = cmd0[2] + (TGT_F[2] - cmd0[2]) * f12
    return c
log = []; T_now = 0.0; ctrl_log = {}
def step_log(tag, fing_cmd, arm_tgt, last_part_T, every=20):
    global T_now
    ctrl(D, arm_tgt, fing_cmd, LAST_FF[FI]); T_now += 1e-3
    return None
# ---- opening route
arm_hold = TGT.copy(); arm_hold_q = None
T_now = 0.0; hand_route_max = 0.0; rk_route_max = 0.0; kt_route_max = 0.0
arm_q = D.qpos[QA].copy()
def run_seg(T_seconds, cmd_fn, tag, arm_fn=None, max_joint_vel=None, exit_info=None):
    global T_now, hand_route_max, rk_route_max, kt_route_max
    n = int(round(T_seconds / 1e-3))
    peak_qd = 0.0
    prev_part = part_T(D).copy()
    for k in range(n):
        t_local = (k + 1) * 1e-3
        if arm_fn is None: arm_tgt = arm_q_hold
        else: arm_tgt = arm_fn(k)
        ctrl(D, arm_tgt, cmd_fn(t_local), LAST_FF[FI]); T_now += 1e-3
        peak_qd = max(peak_qd, float(np.abs(D.qvel[DOF[RA]]).max()))
        if True:
            T = part_T(D)
            h, r_, kk, _hr, _hk = contacts(D)
            hand_route_max = max(hand_route_max, max([abs(x[1]) for x in h] + [0.0]))
            rk_route_max = max(rk_route_max, max([abs(x[1]) for x in r_] + [0.0]))
            kt_route_max = max(kt_route_max, max([abs(x[1]) for x in kk] + [0.0]))
            vel = float(np.linalg.norm(T[:3, 3] - prev_part[:3, 3]) / 0.02 * 1e3); prev_part = T.copy()
            log.append(dict(t=round(T_now, 3), seg=tag, disp_pre_open_mm=round(float(np.linalg.norm(T[:3,3]-pre_open_part[:3,3])*1e3), 2),
                            tilt_pre_open_deg=round(tilt_vs(T, pre_open_part), 2), z_mm=round(float(T[2,3]*1e3), 2), v_mm_s=round(vel, 1),
                            hand=h, rack=r_, kit=kk))
    return peak_qd
arm_q_hold = D.qpos[QA].copy()
peak_route = run_seg(0.3, cmd_route, 'route')
if VARIANT == 'V2':
    peak_rest = run_seg(1.0, lambda t: TGT_F, 'rest_1s', arm_fn=None)
else:
    peak_rest = 0.0
# ---- exit geometry (same rigid path as the search): clearance 30 mm from rack and kit
exit_start_part = part_T(D).copy(); exit_start_T = wrist_T(D).copy()
pW0 = exit_start_T[:3, 3].copy(); R0 = exit_start_T[:3, :3].copy()
def pose_at(s_mm):
    R = Rot.from_rotvec(AX * np.radians(ANG) * (s_mm / 200.0)).as_matrix()
    Tt = np.eye(4); Tt[:3, :3] = R @ R0; Tt[:3, 3] = pW0 + D_EXIT * s_mm * 1e-3 + (R @ (np.zeros(3)))
    return Tt
# exit length: distance along the path until the hand is 30 mm clear of rack and kit (geometry, fingers at TGT_F)
L_exit = None
bp_, bm_, pW_ = hand_base()
for s in np.arange(0, 201, 2.0):
    T = np.eye(4); R = Rot.from_rotvec(AX * np.radians(ANG) * (s / 200.0)).as_matrix(); T[:3, :3] = R; T[:3, 3] = D_EXIT * s * 1e-3
    set_hand(T, bp_, bm_, pW_)
    crk, _ = clearance(OBS_RK, cut=0.035)
    if crk * 1e3 >= 30.0:
        L_exit = s; break
set_hand(np.eye(4), bp_, bm_, pW_)
print('exit length mm (30 mm clearance to rack and kit):', L_exit, flush=True)
T_exit_s = max(L_exit / 50.0, 0.5)     # 50 mm/s along the path
n_exit = int(round(T_exit_s / 1e-3))
arm_prev = D.qpos[QA[RA]].copy(); peak_joint_v = 0.0; max_track = 0.0
arm_targets = {}
def arm_exit(k):
    global arm_prev
    s = min((k + 1) / n_exit * L_exit, L_exit)
    Tt = pose_at(s)
    q = ik_arm(D.qpos[QA].copy(), Tt, iters=3)
    tgt = D.qpos[QA].copy(); tgt[RA] = q[RA]
    arm_targets[k] = q[RA].copy()
    return tgt
exit_part_log = []
peak_exit = 0.0
exit_hand_max = 0.0; exit_rk_max = 0.0; exit_kt_max = 0.0; wrist_err = 0.0; hr_max = 0.0; hk_max = 0.0
qprev = D.qpos[QA[RA]].copy()
for k in range(n_exit):
    tgt = arm_exit(k)
    ctrl(D, tgt, TGT_F, LAST_FF[FI]); T_now += 1e-3
    qd = np.abs(D.qvel[DOF[RA]]).max(); peak_exit = max(peak_exit, float(qd))
    wT = wrist_T(D); wrist_err = max(wrist_err, float(np.linalg.norm(wT[:3, 3] - (pose_at(min((k + 1) / n_exit * L_exit, L_exit))[:3, 3]))) * 1e3)
    if True:
        T = part_T(D); h, r_, kk, hr_, hk_ = contacts(D)
        hr_max = max([x[1] for x in hr_] + [hr_max]); hk_max = max([x[1] for x in hk_] + [hk_max])
        if (k + 1) % 20 == 0: pass
        exit_hand_max = max(exit_hand_max, max([abs(x[1]) for x in h] + [0.0]))
        exit_rk_max = max(exit_rk_max, max([abs(x[1]) for x in r_] + [0.0]))
        exit_kt_max = max(exit_kt_max, max([abs(x[1]) for x in kk] + [0.0]))
        if (k + 1) % 20 == 0: log.append(dict(t=round(T_now, 3), seg='exit', disp_pre_open_mm=round(float(np.linalg.norm(T[:3,3]-pre_open_part[:3,3])*1e3), 2),
                        tilt_pre_open_deg=round(tilt_vs(T, pre_open_part), 2), disp_exit_start_mm=round(float(np.linalg.norm(T[:3,3]-exit_start_part[:3,3])*1e3), 3),
                        rot_exit_start_deg=round(tilt_vs(T, exit_start_part), 3), z_mm=round(float(T[2,3]*1e3), 2), hand=h, rack=r_, kit=kk))
# hold 0.5 s with the hand outside (final window)
final_hist = []
end_arm = D.qpos[QA].copy()
for k in range(500):
    ctrl(D, end_arm, TGT_F, LAST_FF[FI]); T_now += 1e-3
    T = part_T(D); q = Rot.from_matrix(T[:3, :3]).as_quat(); final_hist.append(np.r_[T[:3, 3], q[3], q[0], q[1], q[2]])
h, r_, kk, _a, _b = contacts(D)
hand_end = len(h); final_T = part_T(D).copy()
final_clear_rk = clearance(OBS_RK, cut=0.035)[0] * 1e3
# placement score: history of the final 0.5 s window only (must be >= 0.5 s)
from trimstack import insert_bench as IB2
W = []
for g in sorted(g for g in PARTG if cm_all[g]):
    da = M.geom_dataid[g]
    if da < 0: continue
    va, nv = M.mesh_vertadr[da], M.mesh_vertnum[da]
    W.append(M.mesh_vert[va:va+nv] @ D.geom_xmat[g].reshape(3, 3).T + D.geom_xpos[g])
W = np.vstack(W); verts = (W - final_T[:3, 3]) @ final_T[:3, :3]
slots = {}
for k_, v in SLOTS0.items():
    vv = dict(v); vv['pos'] = [v['pos'][0] + Tr[0], v['pos'][1] + Tr[1], v['pos'][2] + Tr[2]]; vv['floor_m'] = v['floor_m'] + Tr[2]; slots[k_] = vv
P = np.array(final_hist); times = np.linspace(0.0, 0.5, len(P))
sc = score(verts, times, P, slots['D01'], list(slots.values()), robot_touching=(hand_end > 0), warnings=0)
res = dict(wrist_track_err_max_mm=round(wrist_err, 3), hand_rack_max_N=round(hr_max, 3), hand_kit_max_N=round(hk_max, 3), final_clearance_rack_kit_mm=round(final_clear_rk, 2), variant=VARIANT, b=b, route='b (thumb_0 first, then thumb_1 and thumb_2 lower limits)',
           route_hand_max_N=round(hand_route_max, 3), route_rack_max_N=round(rk_route_max, 3), route_kit_max_N=round(kt_route_max, 3),
           exit_length_mm=L_exit, exit_time_s=round(T_exit_s, 3), peak_arm_joint_speed_rad_s=round(peak_exit, 3),
           exit_hand_max_N=round(exit_hand_max, 3), exit_rack_max_N=round(exit_rk_max, 3), exit_kit_max_N=round(exit_kt_max, 3),
           exit_disp_mm_vs_exit_start=round(max([x.get('disp_exit_start_mm', 0) for x in log if x['seg'] == 'exit'] + [0]), 3),
           exit_rot_deg_vs_exit_start=round(max([x.get('rot_exit_start_deg', 0) for x in log if x['seg'] == 'exit'] + [0]), 3),
           criterion_force_le_1N=exit_hand_max <= 1.0, criterion_disp_le_5mm=max([x.get('disp_exit_start_mm', 0) for x in log if x['seg'] == 'exit'] + [0]) <= 5.0,
           criterion_rot_le_2deg=max([x.get('rot_exit_start_deg', 0) for x in log if x['seg'] == 'exit'] + [0]) <= 2.0,
           pre_opening_to_final_disp_mm=round(float(np.linalg.norm(final_T[:3,3]-pre_open_part[:3,3])*1e3), 2),
           pre_opening_to_final_tilt_deg=round(tilt_vs(final_T, pre_open_part), 2), final_hand_contacts=hand_end,
           placement=dict(placed=sc['placed'], failed=sc['failed'], inside=sc['inside'], stable_last_half_s=sc['stable'], partner=sc['partner_side_clear'], mouth=sc['mouth_setback_mm'], lean=sc['lean_side']))
json.dump(dict(summary=res, log=log), open(f'opening_exit_sim2_b3_{VARIANT}.json', 'w'), indent=1, default=str)
print(json.dumps(res, default=str), flush=True)
print('done', flush=True)
