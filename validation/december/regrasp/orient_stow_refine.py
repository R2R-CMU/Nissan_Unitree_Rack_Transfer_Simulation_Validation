import sys, os, json, numpy as np, mujoco
REG = '/home/r2r/nissan-dec-wt-regrasp-orient/validation/december/regrasp'
sys.argv = ['x']
G = {'__file__': REG + '/orient_search.py', '__name__': 'head'}
src = open(REG + '/orient_search.py').read().split('# ---------------- search ----------------')[0]
exec(compile(src, 'head', 'exec'), G)
globals().update({k: v for k, v in G.items() if not k.startswith('__')})
recs = [r for r in json.load(open(REG + '/orient_search.json'))['results']
        if r.get('ik') == 'ok' and r['clear_rack_nonunused_mm'] > 10 and r['clear_rack_mm'] <= 10]
print('stow-dependent candidates', len(recs))

def part_sd_vertices(q, body_prefixes, w):
    """min signed distance (mm) of hand-link mesh vertices to the part outer surface; positive = outside."""
    arm.d.qpos[:] = q
    mujoco.mj_forward(m_app, arm.d)
    best = 1.0
    for g in range(m_app.ngeom):
        bn = m_app.body(m_app.geom_bodyid[g]).name
        if not any(bn.startswith(p) for p in body_prefixes):
            continue
        if m_app.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = m_app.geom_dataid[g]
        adr, n = m_app.mesh_vertadr[mid], m_app.mesh_vertnum[mid]
        vl = m_app.mesh_vert[adr:adr + n]
        vw = arm.d.geom_xpos[g] + vl @ arm.d.geom_xmat[g].reshape(3, 3).T
        sd, _, _ = sdf_world(vw, w)
        best = min(best, float(sd.min()))
    return best * 1000

out = []
for ri, r in enumerate(recs):
    print("cand", ri, flush=True)
    R = frame(r['e_deg'], r['psi_deg'], r['phi_deg'])
    t = np.array(r['wrist_world'])
    qi = arm.solve(M.dock_qpos(ROOT, 'S13').copy(), t, R)
    used = r['digits']; combo = r['combo']
    base = {}
    for d, k in zip(used, combo):
        base.update(DIG[d][2][k])
    best = None
    for ti, tc in enumerate(DIG['thumb'][2]) if 'thumb' not in used else [(None, None)]:
        cfg = dict(base)
        if 'thumb' not in used:
            cfg.update(tc)
        for d in ['index', 'middle']:
            if d not in used:
                cfg.update(DIG[d][2][-1])
        qf = set_fingers(qi, cfg)
        pg = clearance_pergeom(qf)
        dr = min(p[1] for p in pg)
        sdm = part_sd_vertices(qf, ['right_hand_', 'right_wrist'], r['w_mm'] / 1000.0)
        rec = dict(site_x=r['site_x'], w_mm=r['w_mm'], e=r['e_deg'], psi=r['psi_deg'], phi=r['phi_deg'],
                   clear_all_mm=round(dr*1000, 1), hand_vertex_sd_min_mm=round(sdm, 2), thumb_idx=ti, cfg=cfg)
        if best is None or (rec['clear_all_mm'] > best['clear_all_mm']):
            best = rec
    out.append(best)
ok = [o for o in out if o['clear_all_mm'] > 10]
print('candidates where some stow gives all-links clearance > 10 mm:', len(ok))
print('of which hand-vertex sd min > 0 mm (no part intrusion seen):', sum(1 for o in ok if o['hand_vertex_sd_min_mm'] > 0))
for o in sorted(out, key=lambda o: -o['clear_all_mm'])[:8]:
    print({k: o[k] for k in ['site_x','w_mm','e','psi','phi','clear_all_mm','hand_vertex_sd_min_mm','thumb_idx']})
json.dump(out, open(REG + '/orient_stow_refine.json', 'w'), indent=1, default=float)
