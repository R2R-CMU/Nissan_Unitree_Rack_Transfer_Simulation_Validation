"""G2 (physics): box vs mesh pillar, CPU MuJoCo. Robot held at its start pose (qpos rewritten each step).
Usage: g2_physics.py <box.xml> <mesh.xml> <stock.json> <out.json>"""
import json, sys
import numpy as np, mujoco

box_xml, mesh_xml, stock_path, out_path = sys.argv[1:5]
stock = json.load(open(stock_path))
pillars = [f'part_{i+1:02d}' for i, f in enumerate(stock) if f == 'lh_upper_b_pillar']
STEPS = 1000  # 2 s at the scene timestep


def load(path):
    return mujoco.MjModel.from_xml_string(open(path).read())


def robot_dofs(m):
    pelvis = m.body('pelvis').id
    def under(b):
        while b:
            if b == pelvis:
                return True
            b = m.body_parentid[b]
        return b == pelvis
    qadr, dadr = [], []
    for j in range(m.njnt):
        if under(m.jnt_bodyid[j]):
            n = {mujoco.mjtJoint.mjJNT_FREE: 7, mujoco.mjtJoint.mjJNT_BALL: 4}.get(m.jnt_type[j], 1)
            d = {mujoco.mjtJoint.mjJNT_FREE: 6, mujoco.mjtJoint.mjJNT_BALL: 3}.get(m.jnt_type[j], 1)
            qadr += list(range(m.jnt_qposadr[j], m.jnt_qposadr[j] + n))
            dadr += list(range(m.jnt_dofadr[j], m.jnt_dofadr[j] + d))
    return np.array(qadr), np.array(dadr)


def settle(m):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    qa, da = robot_dofs(m)
    q_hold = d.qpos[qa].copy()
    contacts = []
    for _ in range(STEPS):
        d.qpos[qa] = q_hold
        d.qvel[da] = 0.
        mujoco.mj_step(m, d)
        contacts.append(d.ncon)
    return d, dict(max_contacts=int(max(contacts)), last_contacts=int(contacts[-1]))


def angle_deg(q1, q2):
    return float(np.degrees(2 * np.arccos(min(1., abs(float(np.dot(q1, q2)))))))


mb, mm = load(box_xml), load(mesh_xml)
report = dict(pillars=pillars, mass_inertia={}, rest={})
for name in pillars:
    bb, bm = mb.body(name).id, mm.body(name).id
    report['mass_inertia'][name] = dict(
        mass_box=float(mb.body_mass[bb]), mass_mesh=float(mm.body_mass[bm]),
        com_box_m=mb.body_ipos[bb].tolist(), com_mesh_m=mm.body_ipos[bm].tolist(),
        com_diff_mm=float(1e3 * np.linalg.norm(mb.body_ipos[bb] - mm.body_ipos[bm])),
        frame_pos_diff_mm=float(1e3 * np.linalg.norm(mb.body_pos[bb] - mm.body_pos[bm])),
        frame_quat_diff_deg=angle_deg(mb.body_quat[bb], mm.body_quat[bm]),
        inertia_box=mb.body_inertia[bb].tolist(), inertia_mesh=mm.body_inertia[bm].tolist(),
        inertia_rel_diff=float(np.abs(mb.body_inertia[bb] - mm.body_inertia[bm]).max() / mb.body_inertia[bb].max()),
    )
db, cb = settle(mb)
dm, cm = settle(mm)
report['contacts'] = dict(box=cb, mesh=cm)
for name in pillars:
    bb, bm = mb.body(name).id, mm.body(name).id
    pb, pm = db.xpos[bb], dm.xpos[bm]
    qb, qm = db.xquat[bb], dm.xquat[bm]
    report['rest'][name] = dict(dpos_mm=float(1e3 * np.linalg.norm(pb - pm)), dangle_deg=angle_deg(qb, qm),
                                z_box_mm=float(1e3 * pb[2]), z_mesh_mm=float(1e3 * pm[2]))
# Lowest-point check: for a rotation R, min over collision geoms of (R p)z in body frame, box vs mesh
rng = np.random.default_rng(1)
Q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
Q = Q * np.sign(np.linalg.det(Q))
def lowest_box(m, name):
    b = m.body(name).id; zs = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != b or m.geom_contype[g] != 2: continue
        rot = np.empty(9); mujoco.mju_quat2Mat(rot, m.geom_quat[g]); rot = rot.reshape(3, 3)
        R = Q @ rot
        zs.append((Q @ m.geom_pos[g])[2] - np.abs(R[2]) @ m.geom_size[g])
    return min(zs)
def lowest_mesh(m, name):
    b = m.body(name).id; zs = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != b or m.geom_contype[g] != 2 or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH: continue
        adr, num = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
        rot = np.empty(9); mujoco.mju_quat2Mat(rot, m.geom_quat[g]); rot = rot.reshape(3, 3)
        pts = m.geom_pos[g] + m.mesh_vert[adr:adr + num] @ rot.T
        zs.append(float((pts @ Q.T)[:, 2].min()))
    return min(zs)
report['lowest_point_check'] = {n: dict(box=float(lowest_box(mb, n)), mesh=float(lowest_mesh(mm, n))) for n in pillars[:1]}
json.dump(report, open(out_path, 'w'), indent=1)
print(json.dumps({k: report[k] for k in ('contacts', 'lowest_point_check')}, indent=1))
print('rest:', {k: {kk: round(vv, 4) for kk, vv in v.items()} for k, v in list(report['rest'].items())})
print('mass/inertia:', {k: {kk: (round(vv, 6) if isinstance(vv, float) else vv) for kk, vv in v.items() if kk in ('mass_box', 'mass_mesh', 'com_diff_mm', 'frame_pos_diff_mm', 'frame_quat_diff_deg', 'inertia_rel_diff')} for k, v in report['mass_inertia'].items()})
