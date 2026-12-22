"""Placement evaluator (trimstack/place_eval.score) on the FINAL state after the registered retreat, six clearances.
Same procedure as drop_scn3.py (placement, hold at IK target, opening, retreat rows, 0.5 s hold). Scratch; not committed."""
import json, sys
sys.path.insert(0, '.')
exec(open('lean_state.py').read().split('pres = {}')[0])
res = {}
for b in (2, 3, 4, 5, 6, 8):
    Tr = place_for_b(float(b)); mj.mj_forward(M, D)
    for s in range(1000): ctrl(D, TGT.copy(), LAST_CMD[FI], LAST_FF[FI])
    pre = part_T(D).copy(); cmd0 = LAST_CMD[FI].copy()
    times, poses = [], []; t = 0.0
    def push():
        T = part_T(D); q = Rot.from_matrix(T[:3, :3]).as_quat()
        times.append(t); poses.append(np.r_[T[:3, 3], q[3], q[0], q[1], q[2]])
    for s in range(500):
        a = (s + 1) / 500; ctrl(D, TGT.copy(), (1 - a) * cmd0 + a * POST, LAST_FF[FI]); t += 1e-3; push()
    for s in range(1500):
        ctrl(D, TGT.copy(), POST, LAST_FF[FI]); t += 1e-3; push()
    end_rest = part_T(D).copy()
    T_rel_now = wrist_T(D).copy(); q_ret = D.qpos[QA].copy()
    for k in range(len(qa)):
        Tk = fk_wrist(np.array(qa[k], float))
        q_ret = ik_arm(q_ret, T_rel_now @ np.linalg.inv(T_plan0) @ Tk, iters=4)
        arm_t = D.qpos[QA].copy(); arm_t[RA] = q_ret[RA]
        ctrl(D, arm_t, POST, LAST_FF[FI]); t += 1e-3; push()
    for s in range(500):
        ctrl(D, arm_t, POST, LAST_FF[FI]); t += 1e-3; push()
    fin = part_T(D).copy()
    # verts in body frame at the final pose
    W = []
    for g in sorted(g for g in PARTG if cm_all[g]):
        da = M.geom_dataid[g]
        if da < 0: continue
        va, nv = M.mesh_vertadr[da], M.mesh_vertnum[da]
        W.append(M.mesh_vert[va:va+nv] @ D.geom_xmat[g].reshape(3, 3).T + D.geom_xpos[g])
    W = np.vstack(W); verts = (W - fin[:3, 3]) @ fin[:3, :3]
    slots = {}
    for k, v in SLOTS0.items():
        vv = dict(v); vv['pos'] = [v['pos'][0] + Tr[0], v['pos'][1] + Tr[1], v['pos'][2] + Tr[2]]; vv['floor_m'] = v['floor_m'] + Tr[2]; slots[k] = vv
    hand_end = len([r for r in contacts_part(D) if r[0] in HAND_BODIES])
    sc = score(verts, np.array(times), np.array(poses), slots['D01'], list(slots.values()), robot_touching=(hand_end > 0), warnings=0)
    disp = float(np.linalg.norm(fin[:3, 3] - pre[:3, 3]) * 1e3)
    rv = Rot.from_matrix(fin[:3, :3] @ pre[:3, :3].T).as_rotvec()
    res[str(b)] = dict(final_disp_vs_pre_mm=round(disp, 2), final_rot_vs_pre_deg=round(float(np.degrees(np.linalg.norm(rv))), 2),
                       hand_contacts_end=hand_end, placed=sc['placed'], settled_in=sc['settled_in'], correct_opening=sc['correct_opening'],
                       inside=sc['inside'], no_overhang=sc['no_overhang'], mouth_setback_mm=sc['mouth_setback_mm'], stable=sc['stable'],
                       span_mm=sc['final_half_second_span_mm'], ang_deg=sc['final_half_second_angle_deg'], lean_side=sc['lean_side'],
                       partner_side_clear=sc['partner_side_clear'], partner_free_mm=sc['partner_free_width_mm'], failed=sc['failed'],
                       bounds_slot_mm=sc['bounds_slot_mm'], orientation_error_deg=sc['orientation_error_deg'])
    print(b, json.dumps(res[str(b)]), flush=True)
json.dump(res, open('final_eval.json', 'w'), indent=1, default=str)
print('done', flush=True)
