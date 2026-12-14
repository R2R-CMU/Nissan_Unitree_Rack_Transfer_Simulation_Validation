"""Right Dex3-1 kinematics at library contact poses (read-only model use)."""
import json, sys, numpy as np, mujoco
ROOT = '/home/r2r/nissan_workcell_2026-12-13'
m = mujoco.MjModel.from_xml_path(ROOT + '/g1_free.xml')
d = mujoco.MjData(m)
HAND_J = ['right_hand_thumb_0_joint','right_hand_thumb_1_joint','right_hand_thumb_2_joint',
          'right_hand_middle_0_joint','right_hand_middle_1_joint','right_hand_index_0_joint','right_hand_index_1_joint']
DIGIT_J = {'thumb': HAND_J[0:3], 'middle': HAND_J[3:5], 'index': HAND_J[5:7]}
PAD = {'thumb': 'pad_thumb', 'middle': 'pad_middle', 'index': 'pad_index'}
TORQUE = {j: (2.45 if 'thumb_0' in j else 1.4) for j in HAND_J}
WRIST = m.body('right_wrist_yaw_link').id
qadr = {j: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in HAND_J}
dadr = {j: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in HAND_J}
pad_gid = {k: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, v) for k, v in PAD.items()}
pad_r = {k: float(m.geom_size[g][0]) for k, g in pad_gid.items()}

def fk(q_by_joint):
    """Return wrist-frame pad centres and per-digit Jacobians (3 x n_digit joints) in wrist frame."""
    mujoco.mj_resetData(m, d)
    for j, v in q_by_joint.items():
        d.qpos[qadr[j]] = v
    mujoco.mj_forward(m, d)
    Rw = d.xmat[WRIST].reshape(3, 3).copy(); tw = d.xpos[WRIST].copy()
    out = {}
    for dig, joints in DIGIT_J.items():
        g = pad_gid[dig]
        p_w = Rw.T @ (d.geom_xpos[g] - tw)
        jp = np.zeros((3, m.nv))
        mujoco.mj_jacGeom(m, d, jp, None, g)
        cols = [dadr[j] for j in joints]
        J_world = jp[:, cols]
        J_wrist = Rw.T @ J_world            # force map: tau = J^T f_wrist
        out[dig] = dict(p_wrist=p_w.tolist(), J=J_wrist.tolist(), joints=joints, r=pad_r[dig])
    return out, Rw, tw

def config_at(cand, dig):
    """Joint values for a digit at its contact closure fraction."""
    f = [c['closure_fraction'] for c in cand['contacts'] if c['digit'] == dig][0]
    q = {}
    for j in DIGIT_J[dig]:
        q[j] = cand['open'][j] + f * (cand['close'][j] - cand['open'][j])
    return q, f

def pad_at_contact(cand):
    res = {}
    for dig in DIGIT_J:
        if not any(c['digit'] == dig for c in cand['contacts']):
            continue
        q, f = config_at(cand, dig)
        full = {j: cand['close'][j] for j in HAND_J}
        full.update(q)  # digit joints at contact, other digits at close
        out, _, _ = fk(full)
        res[dig] = dict(out[dig], closure_fraction=f, q=q)
    return res

if __name__ == '__main__':
    results = {}
    for part in ['part1', 'part2', 'part3']:
        L = json.load(open('/home/r2r/nissan-dec-runs/libraries/%s.json' % part))
        rows = []
        for cand in L['candidates']:
            T = np.array(cand['T_part_hand'])
            pads = pad_at_contact(cand)
            errs = []
            for c in cand['contacts']:
                pw = np.array(pads[c['digit']]['p_wrist'])
                pp = T[:3, :3] @ pw + T[:3, 3]
                pt = np.array(c['point_part_m']); n = np.array(c['normal_part'])
                n = n / np.linalg.norm(n)
                gap = pp - pt
                errs.append(dict(digit=c['digit'], pad_to_point_mm=round(1000*float(np.linalg.norm(gap)), 2),
                                 pad_along_normal_mm=round(1000*float(gap @ n), 2),
                                 cos_pad_normal=round(float(gap @ n / (np.linalg.norm(gap)+1e-12)), 3)))
            rows.append(dict(id=cand['id'], checks=errs,
                             pads={k: dict(p_wrist=v['p_wrist'], J=v['J'], joints=v['joints'], r=v['r'], closure_fraction=v['closure_fraction'], q=v['q']) for k, v in pads.items()}))
        results[part] = rows
        for r in rows:
            print(part, r['id'], [(e['digit'], e['pad_to_point_mm'], e['pad_along_normal_mm'], e['cos_pad_normal']) for e in r['checks']])
    json.dump(results, open('hand_pads.json', 'w'), indent=1)
