"""Item 1: end-of-rest state per b (2, 3, 5) and the first hand-part contact during the retreat (row, geom pair, push direction).
Reuses the registered procedure of drop_scn3.py (placement, hold at IK target, opening). Scratch; not committed."""
import json, sys
exec(open('drop_scn3.py').read().split('results = {}')[0])
HAND_GEOMS = set(HANDG)
def part_hand_contacts():
    out = []; fr = np.zeros(6)
    for c in range(D.ncon):
        con = D.contact[c]
        if (con.geom1 in PARTG) != (con.geom2 in PARTG):
            other = con.geom2 if con.geom1 in PARTG else con.geom1
            if other in HAND_GEOMS:
                mj.mj_contactForce(M, D, c, fr)
                n = np.array(con.frame[:3]); sgn = 1.0 if con.geom2 in PARTG else -1.0
                push = sgn * fr[0] * n   # force on the part, world frame
                pq = part_T(D)[:3, :3].T @ push
                out.append(dict(hand_geom=M.geom(other).name or str(other), body=M.body(M.geom_bodyid[other]).name,
                                part_geom=M.geom(con.geom1 if other == con.geom2 else con.geom2).name or '',
                                normal_N=round(float(fr[0]), 3), push_on_part=[round(float(x), 3) for x in push], push_part_frame=[round(float(x), 3) for x in pq], dist_mm=round(float(con.dist*1e3), 3)))
    return out
res = {}
arm_hold = TGT.copy()
POST_ = POST
for b in (2, 3, 4, 5, 6, 8):
    Tr = place_for_b(float(b)); mj.mj_forward(M, D)
    for s in range(1000): ctrl(D, arm_hold, LAST_CMD[FI], LAST_FF[FI])
    pre = part_T(D).copy()
    cmd0 = LAST_CMD[FI].copy()
    for s in range(500):
        a = (s + 1) / 500; ctrl(D, arm_hold, (1 - a) * cmd0 + a * POST_, LAST_FF[FI])
    for s in range(1500): ctrl(D, arm_hold, POST_, LAST_FF[FI])
    end = part_T(D).copy()
    st_end = np.zeros(mj.mj_stateSize(M, SPEC)); mj.mj_getState(M, D, st_end, SPEC)
    np.save(f'end_rest_b{b}.npy', st_end)
    disp = float(np.linalg.norm(end[:3, 3] - pre[:3, 3]) * 1e3)
    rot = float(np.degrees(np.linalg.norm(Rot.from_matrix(end[:3, :3] @ pre[:3, :3].T).as_rotvec())))
    T_rel_now = wrist_T(D).copy(); q_ret = D.qpos[QA].copy(); first = None; maxN = 0.0; hist_rows = []
    for k in range(len(qa)):
        Tk = fk_wrist(np.array(qa[k], float))
        q_ret = ik_arm(q_ret, T_rel_now @ np.linalg.inv(T_plan0) @ Tk, iters=4)
        arm_t = D.qpos[QA].copy(); arm_t[RA] = q_ret[RA]
        ctrl(D, arm_t, POST_, LAST_FF[FI])
        pc = part_hand_contacts()
        if pc:
            maxN = max(maxN, max(abs(c['normal_N']) for c in pc))
            if first is None:
                first = dict(row=k, contacts=pc, part_disp_mm_so_far=round(float(np.linalg.norm(part_T(D)[:3,3]-end[:3,3])*1e3),3))
    res[str(b)] = dict(rack_translation_mm=[round(x*1e3,3) for x in Tr], end_rest_disp_mm=round(disp,3), end_rest_rot_deg=round(rot,3),
                       end_rest_part_z_mm=round(float(end[2,3]*1e3),2), first_retreat_contact=first, max_retreat_normal_N=round(maxN,3))
    print(b, json.dumps(res[str(b)])[:900], flush=True)
json.dump(res, open('retreat_first.json','w'), indent=1)
print('done', flush=True)
