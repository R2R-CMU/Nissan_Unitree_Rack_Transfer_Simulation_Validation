"""Steps 3 and 4 of the registered drop-release scenario (c384c1c3): state after the step-2 hold is restored; per b the rack
(static geometry) is placed so the part's lower-face clearance to the D01 shelf is b mm; 1 s rest; opening (0.5 s ramp to the
posture, 1.5 s rest); retreat along the plan's retract path as a rigid relative motion (IK), 1 ms per row; 0.5 s hold."""
import json, time
src = open('drop_scn2.py').read().split('# ---- step 2')[0]
exec(src)
st = np.load('drop_scn2_state.npy')
TGT = np.load('drop_scn2_tgt.npy')
mj.mj_setState(M, D, st, SPEC); mj.mj_forward(M, D)
REL_STATE = st.copy()
mj.mj_setState(M, D, REL_STATE, SPEC); mj.mj_forward(M, D)
INH_HOLD = np.linalg.inv(wrist_T(D)) @ part_T(D)
step2 = json.load(open('drop_scn2.json'))['step2']
def min_clear():
    mj.mj_kinematics(M, D)
    best = 1e9; fromto = np.zeros(6)
    for g in PARTG:
        for r in [SHELF]:
            dd = mj.mj_geomDistance(M, D, g, r, 0.3, fromto); best = min(best, dd)
    return best * 1e3
def part_points():
    pts = []
    mj.mj_kinematics(M, D)
    for gg in PARTG:
        if M.geom_type[gg] == mj.mjtGeom.mjGEOM_MESH:
            da = M.geom_dataid[gg]; va = M.mesh_vertadr[da]; nv = M.mesh_vertnum[da]
            pts.append(M.mesh_vert[va:va + nv] @ D.geom_xmat[gg].reshape(3, 3).T + D.geom_xpos[gg])
        else:
            pts.append(np.array([D.geom_xpos[gg]]))
    return np.vstack(pts)
SHELF_C0 = np.array(D.geom_xpos[SHELF]).copy()
SHELF_TOP0 = float(SHELF_C0[2] + M.geom_size[SHELF][2])
FREE_DOF = int(M.jnt_dofadr[M.joint('part_S15_free').id])
KIT = set(g for g in TC.IDX['rack'] if not (M.geom(g).name or '').startswith('target'))
SIDE = [g for g in TC.IDX['rack'] if g != SHELF and g not in KIT]
TGT_BODIES = sorted(set(int(M.geom_bodyid[g]) for g in range(M.ngeom) if (M.geom(g).name or '').startswith('target')))
ORIG_T = {b: (M.body_pos[b].copy(), M.body_quat[b].copy()) for b in TGT_BODIES}
def set_rack_t(T):
    # moves only the destination rack (target* bodies); the source cart and the other kit parts stay where they are
    for b in TGT_BODIES:
        M.body_pos[b] = ORIG_T[b][0] + np.asarray(T, float); M.body_quat[b] = ORIG_T[b][1].copy()
    mj.mj_kinematics(M, D)
def set_rack(dz_m):
    set_rack_t(np.array([0, 0, dz_m]))
def place_for_b(b):
    # rack (static geometry, all rack geoms together): first the planned release offset (the rack relative to the part as in
    # the insertion plan: rack shift = -(planned release part pose - current part pose)), then a vertical shift so the
    # part-shelf minimum clearance is b mm
    mj.mj_setState(M, D, REL_STATE, SPEC); mj.mj_forward(M, D)
    Tpart_now = part_T(D); Tw_now = wrist_T(D)
    inh_now = np.linalg.inv(Tw_now) @ Tpart_now
    off = (T_plan0 @ inh_now)[:3, 3] - Tpart_now[:3, 3]
    set_rack_t(-off); cl0 = min_clear()
    dz_extra = (cl0 - b) * 1e-3
    T = -off + np.array([0, 0, dz_extra])
    set_rack_t(T)
    return T
def find_dz(b):
    lo, hi = -0.05, 0.4
    f = lambda dz: (set_rack(dz), min_clear())[1] - b
    flo, fhi = f(lo), f(hi)
    if flo * fhi > 0: return None, (flo, fhi)
    for _ in range(60):
        mid = 0.5 * (lo + hi); fm = f(mid)
        if fm * flo > 0: lo, flo = mid, fm
        else: hi, fhi = mid, fm
    return 0.5 * (lo + hi), None
def contact_summary(Dx):
    part_hand = 0; part_hand_f = 0.; part_wall = 0; part_wall_pen = 0.; part_shelf = 0; fr = np.zeros(6); hb = set(); kit_c = [0]
    for c in range(Dx.ncon):
        con = Dx.contact[c]
        g1, g2 = con.geom1, con.geom2
        if g1 in PARTG or g2 in PARTG:
            other = g2 if g1 in PARTG else g1
            mj.mj_contactForce(M, Dx, c, fr)
            if other in HANDG: part_hand += 1; part_hand_f = max(part_hand_f, abs(fr[0])); hb.add(int(M.geom_bodyid[other]))
            if other in SIDE: part_wall += 1; part_wall_pen = max(part_wall_pen, -con.dist * 1e3)
            if other in KIT: part_kit = globals().get('part_kit', 0)
            if other in KIT: kit_c[0] += 1
            if other == SHELF: part_shelf += 1
    return dict(hand=part_hand, hand_bodies=len(hb), hand_max_N=round(part_hand_f, 3), wall=part_wall, wall_pen_mm=round(part_wall_pen, 3), shelf=part_shelf, kit=kit_c[0])
def rest_speed(hist):
    p = np.array([h[0] for h in hist]); R = [h[1] for h in hist]
    dt_ = 0.5
    v = np.linalg.norm(p[-1] - p[-500]) / 0.499
    w = np.degrees(np.linalg.norm((R[-1] * R[-500].inv()).as_rotvec())) / 0.499
    return round(float(v), 3), round(float(w), 3)
results = {}
T_p0 = None
for b in (2, 3, 4, 5, 6, 8):
    t0 = time.time()
    mj.mj_setState(M, D, REL_STATE, SPEC); mj.mj_forward(M, D)
    Tr = place_for_b(float(b))
    dz = Tr[2]
    mj.mj_forward(M, D)
    clear_set = min_clear()
    wall_at_place = sum(1 for c in range(D.ncon) if (D.contact[c].geom1 in PARTG and D.contact[c].geom2 in SIDE) or (D.contact[c].geom2 in PARTG and D.contact[c].geom1 in SIDE))
    held0 = part_T(D)
    # 1 s rest, held (grip command, arm at the release posture target)
    arm_tgt = snapq[QA].copy(); arm_tgt[RA] = ik_arm(snapq[QA], wrist_T(D) @ np.eye(4), iters=1)[RA] if False else arm_tgt[RA]
    arm_hold = TGT.copy()
    for s in range(1000):
        ctrl(D, arm_hold, LAST_CMD[FI], LAST_FF[FI])
    pre = part_T(D).copy(); pre_cont = contact_summary(D)
    ih_pre = np.linalg.inv(wrist_T(D)) @ pre; drift_pre_mm = float(np.linalg.norm(ih_pre[:3, 3] - INH_HOLD[:3, 3]) * 1e3)
    abort = (pre_cont['hand_bodies'] < 3) or (drift_pre_mm > 2.0)
    if abort:
        results[str(b)] = dict(status='not started', hand_bodies_before_opening=pre_cont['hand_bodies'], drift_mm=round(drift_pre_mm, 3)); print(b, results[str(b)], flush=True); continue
    # opening: fingers ramp to the posture over 0.5 s, then 1.5 s rest
    hist = []
    cmd0 = LAST_CMD[FI].copy()
    max_open = dict(hand=0, hand_max_N=0., wall=0, wall_pen_mm=0., shelf=0)
    peak_vz = 0.
    for s in range(500):
        a = (s + 1) / 500
        cmd = (1 - a) * cmd0 + a * POST
        ctrl(D, arm_hold, cmd, LAST_FF[FI])
        c = contact_summary(D)
        for k in ('hand',): max_open[k] = max(max_open[k], c[k])
        max_open['hand_max_N'] = max(max_open['hand_max_N'], c['hand_max_N'])
        max_open['wall'] = max(max_open['wall'], c['wall']); max_open['wall_pen_mm'] = max(max_open['wall_pen_mm'], c['wall_pen_mm'])
        peak_vz = max(peak_vz, abs(float(D.qvel[FREE_DOF + 2])))
    for s in range(1500):
        ctrl(D, arm_hold, POST, LAST_FF[FI])
        T = part_T(D); hist.append((T[:3, 3].copy() * 1e3, T[:3, :3].copy() if False else Rot.from_matrix(T[:3, :3])))
        c = contact_summary(D)
        max_open['wall'] = max(max_open['wall'], c['wall']); max_open['wall_pen_mm'] = max(max_open['wall_pen_mm'], c['wall_pen_mm'])
    end_rest = part_T(D).copy(); end_cont = contact_summary(D)
    v_end, w_end = rest_speed(hist) if len(hist) >= 500 else (None, None)
    # retreat: plan retract path as a rigid relative motion of the wrist (IK), 1 ms per row, fingers at the posture
    T_rel_now = wrist_T(D).copy()
    ret_hand_max = 0.; ret_wall = 0; ret_pen = 0.; part_start = part_T(D).copy()
    q_ret = D.qpos[QA].copy()
    for k in range(len(qa)):
        Tk = fk_wrist(np.array(qa[k], float))
        Tt = T_rel_now @ np.linalg.inv(T_plan0) @ Tk
        q_ret = ik_arm(q_ret, Tt, iters=4)
        arm_t = D.qpos[QA].copy(); arm_t[RA] = q_ret[RA]
        ctrl(D, arm_t, POST, LAST_FF[FI])
        c = contact_summary(D)
        ret_hand_max = max(ret_hand_max, c['hand_max_N']); ret_wall = max(ret_wall, c['wall']); ret_pen = max(ret_pen, c['wall_pen_mm'])
    for s in range(500):
        ctrl(D, arm_t, POST, LAST_FF[FI])
    fin = part_T(D); fin_c = contact_summary(D)
    fin_disp = float(np.linalg.norm(fin[:3, 3] - pre[:3, 3]) * 1e3)
    fin_rot = float(np.degrees(np.linalg.norm(Rot.from_matrix(fin[:3, :3] @ pre[:3, :3].T).as_rotvec())))
    results[str(b)] = dict(
        rack_translation_mm=[round(x * 1e3, 3) for x in Tr], wall_contacts_at_placement=wall_at_place, clearance_set_mm=round(clear_set, 3), part_held_before_opening=dict(drift_mm=round(drift_pre_mm, 3), hand_bodies=pre_cont['hand_bodies'], hand_max_N=pre_cont['hand_max_N']),
        pre_opening_contacts=pre_cont, rest_speed_mm_s_rot_deg_s=dict(v=v_end, w=w_end),
        end_of_rest_contacts=end_cont, opening_max=max_open, peak_vz_mm_s_during_opening=round(peak_vz * 1e3, 2),
        retreat=dict(hand_max_N=round(ret_hand_max, 3), wall_contacts_max=ret_wall, wall_pen_mm=round(ret_pen, 3)),
        final_contacts=fin_c, final_disp_mm=round(fin_disp, 3), final_rot_deg=round(fin_rot, 3),
        part_z_pre_mm=round(float(pre[2, 3] * 1e3), 2), part_z_end_rest_mm=round(float(end_rest[2, 3] * 1e3), 2),
        wall_s=round(time.time() - t0, 1))
    print(b, json.dumps(results[str(b)]), flush=True)
json.dump(dict(step2=step2, steps34=results), open('drop_scn3.json', 'w'), indent=1)
print('done', flush=True)
