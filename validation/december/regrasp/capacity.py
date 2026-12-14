"""Stage 1+2: Dex3-1 digit capacity and per-candidate / grid wrench margins. Writes capacity.json."""
import json, numpy as np, trimesh, mujoco
from wlp import max_scale, gravity_target, max_normal_each, G
import hand_model as H

ROOT = '/home/r2r/nissan_workcell_2026-12-13'
import os
_RUNS = os.environ.get('TRIM_RUNS')
if not _RUNS or os.path.realpath(_RUNS) == '/home/r2r/nissan-dec-runs':
    raise SystemExit('set TRIM_RUNS to a private run dir (never the live archive)')
LIB = _RUNS + '/libraries/%s.json'
scene = json.load(open(ROOT + '/scene.json'))
PARTS = {p['id']: p for p in scene['parts']}
PADS = json.load(open('hand_pads.json'))
KP_HAND = 10.0
PERP_CAP = None  # None: out-of-plane force of 2-joint digits carried by finger structure (MuJoCo-like, primary). 0.0 = strict sensitivity
MU = {'spec': (0.65, 0.002), 'sim': (1.7, 0.015)}   # (mu, torsional mu in m) ; sim = MuJoCo max(pad, part)
# Placement quats (wxyz) from the library records (source orientation of each part)
SRC_Q = {'part1': [0.70710678, 0.70710678, 0, 0], 'part2': [1, 0, 0, 0], 'part3': [1, 0, 0, 0]}

def quat2mat(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def Ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1., 0], [-s, 0, c]])

LIMIT = {j: H.TORQUE[j] for j in H.HAND_J}

def digit_T(joints, allow, mode):
    lim = np.array([LIMIT[j] for j in joints])
    if mode == 'limit':
        return lim
    return np.minimum(lim, KP_HAND*allow)   # as commanded: kp * closure allowance, capped at limit

def contacts_for(cand, part, fric, mode, pads):
    mu, mu_t = MU[fric]
    T_ph = np.array(cand['T_part_hand']); R_ph = T_ph[:3, :3]
    out = []
    for c in cand['contacts']:
        pad = pads[c['digit']]
        A = (np.array(pad['J']).T @ R_ph.T)            # k x 3 : tau = A F_part
        allow = cand['closure_allowance_rad']
        T = digit_T(pad['joints'], allow, mode)
        J = np.array(pad['J'])
        perp = None
        if J.shape[1] == 2 and PERP_CAP is not None:   # 2-joint digit: pad force out of its joint plane
            e = np.cross(J[:, 0], J[:, 1]); e = e/np.linalg.norm(e)
            perp = R_ph @ e
        out.append(dict(p=np.array(c['point_part_m']), n=np.array(c['normal_part']), mu=mu, mu_t=mu_t,
                        A=A, T=T, digit=c['digit'], perp=perp, perp_cap=PERP_CAP))
    return out

def gravity_sets(part_id):
    Rs = quat2mat(SRC_Q[part_id])
    gw = np.array([0, 0, -G])
    src = [Rs.T @ gw]
    turn = [((Ry(th) @ Rs).T @ gw, th) for th in np.linspace(-1.45, 1.45, 59)]
    k = np.arange(300) + .5
    phi = np.arccos(1 - 2*k/300); th = np.pi*(1+5**.5)*k
    sph = np.column_stack([np.cos(th)*np.sin(phi), np.sin(th)*np.sin(phi), np.cos(phi)]) * G
    return src, turn, sph

def margins(contacts, part, com, p_ref, part_id):
    m = part['mass_kg']
    src, turn, sph = gravity_sets(part_id)
    lam = lambda g: max_scale(contacts, p_ref, gravity_target(m, com, p_ref, g))[0]
    l_src = lam(src[0])
    l_turn = [lam(g) for g, _ in turn]
    l_sph = [lam(g) for g in sph]
    return dict(src=l_src, turn_min=min(l_turn), turn_worst_theta=float(turn[int(np.argmin(l_turn))][1]),
                sphere_min=min(l_sph))

def pinch_moment(contacts, p_ref):
    """Max resistible moment about the axis joining the two most separated contacts (zero net force)."""
    P = np.array([c['p'] for c in contacts])
    i, j = np.unravel_index(np.argmax(np.linalg.norm(P[:, None]-P[None], axis=2)), (len(P), len(P)))
    a = P[j]-P[i]; a = a/np.linalg.norm(a)
    vals = []
    for s in (1, -1):
        v, _ = max_scale(contacts, p_ref, np.concatenate([np.zeros(3), s*a]))
        vals.append(v)
    return min(vals), float(np.linalg.norm(P[j]-P[i]))


def aperture_limits(n=3000, seed=1):
    """Max thumb-index and thumb-middle pad centre separations over the hand joint ranges (wrist frame)."""
    rng = np.random.default_rng(seed)
    lo = {j: m_lo for j, m_lo in zip(H.HAND_J, [H.m.jnt_range[H.mujoco.mj_name2id(H.m, H.mujoco.mjtObj.mjOBJ_JOINT, j), 0] for j in H.HAND_J])}
    hi = {j: H.m.jnt_range[H.mujoco.mj_name2id(H.m, H.mujoco.mjtObj.mjOBJ_JOINT, j), 1] for j in H.HAND_J}
    best = {'thumb-index': 0., 'thumb-middle': 0.}
    for _ in range(n):
        q = {j: rng.uniform(lo[j], hi[j]) for j in H.HAND_J}
        out, _, _ = H.fk(q)
        t = np.array(out['thumb']['p_wrist']); i = np.array(out['index']['p_wrist']); md = np.array(out['middle']['p_wrist'])
        best['thumb-index'] = max(best['thumb-index'], float(np.linalg.norm(t-i)))
        best['thumb-middle'] = max(best['thumb-middle'], float(np.linalg.norm(t-md)))
    return best

def mesh_for(part_id):
    return trimesh.load(ROOT + '/parts/%s/visual.stl' % part_id, force='mesh')

def hit(mesh, origin, direction):
    """First surface hit along a ray; returns (point, inward normal) or None."""
    locs, ray_idx, tri = mesh.ray.intersects_location([origin], [direction], multiple_hits=False)
    if len(locs) == 0:
        return None
    p = locs[0]
    n = -mesh.face_normals[tri[0]]          # inward (into part)
    d = np.asarray(direction, float)
    if n @ d < 0:
        n = -n
    return p, n

def lib_normal_caps(lib_rows, mode):
    """Per-digit max normal force (N) at the pads, min over the library candidates (sim friction not used)."""
    caps = {'thumb': [], 'index': [], 'middle': []}
    for row in lib_rows:
        cand = row['cand']; pads = row['pads']
        for c in cand['contacts']:
            pad = pads[c['digit']]
            T = digit_T(pad['joints'], cand['closure_allowance_rad'], mode)
            R_ph = np.array(cand['T_part_hand'])[:3, :3]
            A = np.array(pad['J']).T @ R_ph.T
            cont = [dict(p=np.array(c['point_part_m']), n=np.array(c['normal_part']), mu=1.7, mu_t=0.015, A=A, T=T)]
            caps[c['digit']].append(max_normal_each(cont, np.array(c['point_part_m']))[0])
    return {k: float(np.min(v)) for k, v in caps.items() if v}

def lib_rows_for(part_id, L, PADS_ALL):
    return [dict(cand=c, pads=r['pads']) for c, r in zip(L['candidates'], PADS_ALL[part_id])]

if __name__ == '__main__':
    import sys, time
    t0 = time.time()
    out = {'assumptions': dict(KP_HAND=KP_HAND, MU=MU, G=G,
                               torque_limit_joint=dict(thumb_0=2.45, others=1.4),
                               as_commanded='min(limit, kp*closure_allowance_rad)',
                               friction_spec='part only mu=0.65, torsion 0.002',
                               friction_sim='MuJoCo max(pad 1.7, part 0.65), torsion max(0.015,0.002)',
                               gravity='source orientation, hand pitch sweep +-1.45 rad about world Y, and 300 sphere directions')}
    out['aperture_m'] = aperture_limits()
    print('aperture', out['aperture_m'])
    # per-digit capacity table
    dig = {}
    for mode in ['limit', 'cmd']:
        dig[mode] = {}
        for k, v in [('thumb_0', 2.45), ('other', 1.4)]:
            pass
    out['digit_joint_torque_Nm'] = dict(limit=dict(thumb_0=2.45, others=1.4),
                                       as_commanded={'closure_allowance_0.042': 10*0.042, 'closure_allowance_0.08': 10*0.08, 'closure_allowance_0.12': 10*0.12})
    cand_out = {}
    grid_out = {}
    for part_id in ['part1', 'part2', 'part3']:
        part = PARTS[part_id]; com = np.array(part['com_m'])
        L = json.load(open(LIB % part_id))
        rows = [dict(cand=c, pads=r['pads']) for c, r in zip(L['candidates'], PADS[part_id])]
        cand_out[part_id] = []
        for row in rows:
            cand = row['cand']
            res = dict(id=cand['id'], digits=[c['digit'] for c in cand['contacts']], closure_allowance=cand['closure_allowance_rad'],
                       lib_max_payload_moment=cand.get('max_payload_moment_Nm'), bench_full=cand.get('bench_full'),
                       clear_draw_m=cand.get('clear_draw_m'))
            contacts_pts = np.array([c['point_part_m'] for c in cand['contacts']])
            p_ref = contacts_pts.mean(0)
            res['p_ref'] = p_ref.round(4).tolist()
            res['arm_to_com_m'] = float(np.linalg.norm(com - p_ref))
            res['gravity_moment_worst_Nm'] = float(part['mass_kg']*G*res['arm_to_com_m'])
            for fric in ['spec', 'sim']:
                for mode in ['limit', 'cmd']:
                    cts = contacts_for(cand, part, fric, mode, row['pads'])
                    mg = margins(cts, part, com, p_ref, part_id)
                    pm, span = pinch_moment(cts, p_ref)
                    res['%s_%s' % (fric, mode)] = dict(margins=mg, pinch_moment_Nm=pm, pinch_span_m=span,
                                                    normal_max_N=max_normal_each(cts, p_ref))
            cand_out[part_id].append(res)
            print(part_id, cand['id'], 'arm %.3f' % res['arm_to_com_m'], 'lib M %.3f' % (cand.get('max_payload_moment_Nm') or 0),
                  'sim/limit src %.2f turn %.2f sph %.2f pinchM %.3f' % (res['sim_limit']['margins']['src'], res['sim_limit']['margins']['turn_min'], res['sim_limit']['margins']['sphere_min'], res['sim_limit']['pinch_moment_Nm']),
                  '| sim/cmd src %.2f turn %.2f' % (res['sim_cmd']['margins']['src'], res['sim_cmd']['margins']['turn_min']),
                  '| spec/cmd turn %.2f' % res['spec_cmd']['margins']['turn_min'], flush=True)
        out['candidates'] = cand_out
        json.dump(out, open('capacity.json' if PERP_CAP is None else 'capacity_strict.json', 'w'), indent=1, default=float)
    print('done', round(time.time()-t0, 1), 's')
