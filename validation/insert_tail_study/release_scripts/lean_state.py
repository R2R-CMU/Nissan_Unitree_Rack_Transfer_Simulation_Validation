"""Item 0a: what is the rotation of the part at the end of rest (before the retreat)? Axis in the rack frame, side, contacts,
time course during the opening (hand contacts vs tilt), and place_eval.score on the end-of-rest state. Scratch; not committed."""
import json, sys
sys.path.insert(0, '.')
exec(open('retreat_first.py').read().split('res = {}')[0])
HAND_BODIES = set(M.body(M.geom_bodyid[g]).name for g in TC.IDX['hand']) | set(M.body(M.geom_bodyid[g]).name for g in TC.IDX['wrist'])
def contacts_part(Dx):
    rows = []; fr = np.zeros(6)
    for c in range(Dx.ncon):
        con = Dx.contact[c]
        if con.geom1 in PARTG or con.geom2 in PARTG:
            other = con.geom2 if con.geom1 in PARTG else con.geom1
            mj.mj_contactForce(M, Dx, c, fr)
            rows.append((M.body(M.geom_bodyid[other]).name, M.geom(other).name, round(float(fr[0]), 2), round(float(con.dist * 1e3), 3)))
    return rows
from trimstack import insert_bench as IB
from trimstack.place_eval import score
from trimstack.job import ROOT
SLOTS0 = IB.dest_slots(ROOT)
def wall_shelf_contacts(Dx):
    out = []
    fr = np.zeros(6)
    for c in range(Dx.ncon):
        con = Dx.contact[c]
        if (con.geom1 in PARTG) != (con.geom2 in PARTG):
            other = con.geom2 if con.geom1 in PARTG else con.geom1
            if other in PARTG or not cm_all[other]: continue
            if other in KIT: continue
            out.append((M.geom(other).name or str(other), M.body(M.geom_bodyid[other]).name, round(float(con.dist * 1e3), 3)))
    return out
cm_all = (M.geom_contype | M.geom_conaffinity) != 0
pres = {}
res = {}
for b in (2, 3, 4, 5, 6, 8):
    Tr = place_for_b(float(b)); mj.mj_forward(M, D)
    for s in range(1000): ctrl(D, TGT.copy(), LAST_CMD[FI], LAST_FF[FI])
    pre = part_T(D).copy()
    cmd0 = LAST_CMD[FI].copy()
    times, poses, tl = [], [], []
    t = 0.0
    def rec(tag, hand_n):
        T = part_T(D)
        q = Rot.from_matrix(T[:3, :3]).as_quat(); quat_wxyz = [q[3], q[0], q[1], q[2]]
        rv = Rot.from_matrix(T[:3, :3] @ pre[:3, :3].T).as_rotvec()
        tl.append(dict(t=round(t, 3), tag=tag, tilt_deg=round(float(np.degrees(np.linalg.norm(rv))), 3), axis_world=[round(float(x), 3) for x in (rv / max(np.linalg.norm(rv), 1e-12))],
                       hand_bodies=len(set(r[1] for r in []))))
    cnt = 0
    for s in range(500):
        a = (s + 1) / 500; ctrl(D, TGT.copy(), (1 - a) * cmd0 + a * POST, LAST_FF[FI]); t += 1e-3
        T = part_T(D); q = Rot.from_matrix(T[:3, :3]).as_quat(); times.append(t); poses.append(np.r_[T[:3, 3], q[3], q[0], q[1], q[2]])
        if s % 50 == 49:
            c = contacts_part(D); hb = sorted(set(r[0] for r in c if r[0] in HAND_BODIES)); wc = wall_shelf_contacts(D)
            rv = Rot.from_matrix(T[:3, :3] @ pre[:3, :3].T).as_rotvec()
            tl.append(dict(t=round(t, 3), phase='opening', tilt_deg=round(float(np.degrees(np.linalg.norm(rv))), 3), hand_bodies=hb, wall_or_shelf=wc[:4], n_wall_shelf=len(wc)))
    for s in range(1500):
        ctrl(D, TGT.copy(), POST, LAST_FF[FI]); t += 1e-3
        T = part_T(D); q = Rot.from_matrix(T[:3, :3]).as_quat(); times.append(t); poses.append(np.r_[T[:3, 3], q[3], q[0], q[1], q[2]])
        if s % 250 == 249:
            c = contacts_part(D); hb = sorted(set(r[0] for r in c if r[0] in HAND_BODIES)); wc = wall_shelf_contacts(D)
            rv = Rot.from_matrix(T[:3, :3] @ pre[:3, :3].T).as_rotvec()
            tl.append(dict(t=round(t, 3), phase='rest', tilt_deg=round(float(np.degrees(np.linalg.norm(rv))), 3), hand_bodies=hb, wall_or_shelf=wc[:6], n_wall_shelf=len(wc)))
    end = part_T(D).copy()
    rv_end = Rot.from_matrix(end[:3, :3] @ pre[:3, :3].T).as_rotvec()
    axis_world = rv_end / np.linalg.norm(rv_end)
    # verts in the part body frame
    W = []
    fr_ = np.zeros(6)
    for g in PART_G if False else sorted(g for g in PARTG if cm_all[g]):
        da = M.geom_dataid[g]
        if da < 0: continue
        va, nv = M.mesh_vertadr[da], M.mesh_vertnum[da]
        W.append(M.mesh_vert[va:va+nv] @ D.geom_xmat[g].reshape(3, 3).T + D.geom_xpos[g])
    W = np.vstack(W)
    verts = (W - end[:3, 3]) @ end[:3, :3]
    slots = {}
    for k, v in SLOTS0.items():
        vv = dict(v); vv['pos'] = [v['pos'][0] + Tr[0], v['pos'][1] + Tr[1], v['pos'][2] + Tr[2]]; vv['floor_m'] = v['floor_m'] + Tr[2]
        slots[k] = vv
    dest = slots['D01']
    hand_end = len([r for r in contacts_part(D) if r[0] in HAND_BODIES])
    P = np.array(poses)
    sc = score(verts, np.array(times), P, dest, list(slots.values()), robot_touching=(hand_end > 0), warnings=0)
    c_end = contacts_part(D)
    res[str(b)] = dict(rack_translation_mm=[round(x*1e3, 3) for x in Tr], tilt_deg_end=round(float(np.degrees(np.linalg.norm(rv_end))), 3),
                       axis_world_end=[round(float(x), 3) for x in axis_world], end_contacts_part=[(r[0], r[1], r[3]) for r in c_end],
                       place_eval={k: sc[k] for k in sc if k not in ('bounds_slot_mm',)}, bounds_slot_mm=sc['bounds_slot_mm'], timeline=tl)
    print(b, 'tilt', res[str(b)]['tilt_deg_end'], 'axis', res[str(b)]['axis_world_end'], 'lean', sc['lean_side'], 'settled_in', sc['settled_in'], 'failed', sc['failed'], flush=True)
json.dump(res, open('lean_state.json', 'w'), indent=1, default=str)
print('done', flush=True)
