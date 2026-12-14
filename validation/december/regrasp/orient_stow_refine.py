"""Stow refinement for stow-dependent candidates from orient_search.json.

A candidate is stow-dependent when its rack clearance with the unused digit excluded is > 10 mm but with the search's
fixed stow pose it is <= 10 mm. For each such candidate this script (1) keeps the search's wrist pose and grasping
digit configs, (2) enumerates the unused digit's full config grid, (3) keeps only stow configs with rack clearance
> 10 mm over all right-arm/hand geoms, floor margin > 50 mm, and no intrusion of the NON-contact links (the wrist and
the unused digit) into the part outer surface (signed distance > -0.5 mm), and (4) for the best feasible stow runs the
wrench LP (spec and sim friction, command cap and joint cap) on the grasping contacts, as in orient_search.py.

Reads orient_search.json (same directory). Writes orient_stow_refine.json. Usage: TRIM_ROOT=... TRIM_RUNS=... python -B orient_stow_refine.py
"""
import sys, os, json, numpy as np, mujoco

REG = os.path.dirname(os.path.abspath(__file__))
sys.argv = ['x']
HEADG = {'__file__': os.path.join(REG, 'orient_search.py'), '__name__': 'head'}
_src = open(os.path.join(REG, 'orient_search.py')).read().split('# ---------------- search ----------------')[0]
exec(compile(_src, 'head', 'exec'), HEADG)
globals().update({k: v for k, v in HEADG.items() if not k.startswith('__')})

CAPS = Gd.caps_for('part1')
GRAV_SRC = RS.T @ np.array([0, 0, -9.81])
GRAV_TURN = [(C.Ry(th) @ RS).T @ np.array([0, 0, -9.81]) for th in np.linspace(-1.45, 1.45, 15)]
START = M.dock_qpos(ROOT, 'S13')


def geoms_for(prefixes):
    out = []
    for g in robot_geoms:
        bn = m_app.body(m_app.geom_bodyid[g]).name
        if any(bn.startswith(p) for p in prefixes):
            out.append(g)
    return out


def pergeom_subset(q, geoms):
    """(rack min distance, floor min distance) over the given geoms (m), 0.1 m cap."""
    arm.d.qpos[:] = q
    mujoco.mj_forward(m_app, arm.d)
    fr = np.zeros(6)
    dr, df = 0.1, 0.1
    for g in geoms:
        for r in rack_geoms:
            dd = mujoco.mj_geomDistance(m_app, arm.d, g, r, 0.1, fr)
            dr = min(dr, dd)
        df = min(df, mujoco.mj_geomDistance(m_app, arm.d, g, floor_gid, 0.1, fr))
    return dr, df


def part_sd_min(q, geoms, w):
    """Min signed distance (m) from the collision geoms in `geoms` to the part outer surface (positive = outside).
    Spheres: centre distance minus radius. Boxes: the 8 corners. Meshes: vertices. Visual-only geoms are skipped.
    Limitation: a part edge poking through a coarse mesh face between vertices is not detected."""
    arm.d.qpos[:] = q
    mujoco.mj_forward(m_app, arm.d)
    best = 1.0
    for g in geoms:
        if m_app.geom_contype[g] == 0 and m_app.geom_conaffinity[g] == 0:
            continue
        gt = m_app.geom_type[g]
        xp = arm.d.geom_xpos[g]; xm = arm.d.geom_xmat[g].reshape(3, 3)
        if gt == mujoco.mjtGeom.mjGEOM_SPHERE:
            sd, _, _ = sdf_world(xp[None], w)
            best = min(best, float(sd[0] - m_app.geom_size[g][0]))
        elif gt == mujoco.mjtGeom.mjGEOM_BOX:
            half = m_app.geom_size[g]
            signs = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)], float)
            corners = xp + (signs * half) @ xm.T
            sd, _, _ = sdf_world(corners, w)
            best = min(best, float(sd.min()))
        elif gt == mujoco.mjtGeom.mjGEOM_MESH:
            mid = m_app.geom_dataid[g]
            adr, n = m_app.mesh_vertadr[mid], m_app.mesh_vertnum[mid]
            vw = xp + m_app.mesh_vert[adr:adr + n] @ xm.T
            sd, _, _ = sdf_world(vw, w)
            best = min(best, float(sd.min()))
    return best


def contact_lp(t, R, w, digits, combo):
    """Wrench LP on the grasping contacts (same conventions as orient_search.py). Returns dict or None."""
    pads = []
    for d, k in zip(digits, combo):
        P = {'thumb': PT, 'index': PI, 'middle': PM}[d]
        R_d = {'thumb': RT, 'index': RI, 'middle': RM}[d]
        pads.append((d, t + R @ P[k], R_d))
    vecs = np.array([p[1] for p in pads])
    rad = np.array([p[2] for p in pads])
    sd, sp_w, nout_w = sdf_world(vecs, w)
    pw = pos_w(w)
    cts_base = [dict(p=(sp_w[i] - pw) @ Rp, n=(-nout_w[i]) @ Rp, dig=digits[i]) for i in range(len(digits))]
    pref = np.mean([c['p'] for c in cts_base], axis=0)
    lam = {}
    for fric, (mu, mut) in [('spec', (0.65, 0.002)), ('sim', (1.7, 0.015))]:
        for mode in ['limit', 'cmd']:
            caps = CAPS[mode]
            cts = [dict(p=c['p'], n=c['n'], mu=mu, mu_t=mut, Nmax=caps[c['dig']]) for c in cts_base]
            src = max_scale(cts, pref, gravity_target(M_PART, COM_P, pref, GRAV_SRC))[0]
            turn = min(max_scale(cts, pref, gravity_target(M_PART, COM_P, pref, g))[0] for g in GRAV_TURN)
            lam['%s_%s' % (fric, mode)] = dict(src=round(src, 3), turn_min=round(turn, 3))
    return dict(surface_resid_mm=[round(float(abs(x)) * 1000, 3) for x in sd - rad], lambda_=lam)


recs = [r for r in json.load(open(os.path.join(REG, 'orient_search.json')))['results']
        if r.get('ik') == 'ok' and r['clear_rack_nonunused_mm'] > 10]
recs = recs[:int(os.environ.get('REFINE_LIMIT', '1000000'))]
print('stow-dependent candidates', len(recs), flush=True)
out = []
for ri, r in enumerate(recs):
    R = frame(r['e_deg'], r['psi_deg'], r['phi_deg'])
    t = np.array(r['wrist_world'])
    w = r['w_mm'] / 1000.0
    digits, combo = r['digits'], r['combo']
    unused = [d for d in ['thumb', 'index', 'middle'] if d not in digits]
    assert len(unused) <= 1
    base = {}
    for d, k in zip(digits, combo):
        base.update(DIG[d][2][k])
    rec = dict(idx=ri, site_x=r['site_x'], w_mm=r['w_mm'], e=r['e_deg'], psi=r['psi_deg'], phi=r['phi_deg'],
               digits=digits, combo=combo, unused=unused, search_clear_all_mm=r['clear_rack_mm'])
    try:
        qi = arm.solve(START.copy(), t, R)
    except M.Unreachable as ex:
        rec.update(status='ik_fail', note=str(ex)); out.append(rec); continue
    wrist_geoms = geoms_for(['right_wrist_'])
    cfg0 = dict(base)
    for u in unused:
        cfg0.update(DIG[u][2][0])
    qf0 = set_fingers(qi, cfg0)
    fixed_geoms = [g for g in robot_geoms if not any(m_app.body(m_app.geom_bodyid[g]).name.startswith('right_hand_%s_' % u) for u in unused)]
    dr_fixed, df_fixed = pergeom_subset(qf0, fixed_geoms)
    sd_wrist = part_sd_min(qf0, wrist_geoms, w)
    best = None
    tried = []
    if unused:
        u = unused[0]
        ugeoms = geoms_for(['right_hand_%s_' % u])
        for k, ucfg in enumerate(DIG[u][2]):
            qf = set_fingers(qi, {**cfg0, **ucfg})
            dr_u, df_u = pergeom_subset(qf, ugeoms)
            sd_u = part_sd_min(qf, ugeoms, w)
            dr_all = min(dr_fixed, dr_u); df_all = min(df_fixed, df_u); sd_min = min(sd_wrist, sd_u)
            feas = dr_all > 0.010 and df_all > 0.050 and sd_min > -0.0005
            tried.append((k, dr_all, df_all, sd_min, feas, ucfg))
            if feas and (best is None or dr_all > best[1]):
                best = (k, dr_all, df_all, sd_min, ucfg)
    else:
        dr_all, df_all, sd_min = dr_fixed, df_fixed, sd_wrist
        feas = dr_all > 0.010 and df_all > 0.050 and sd_min > -0.0005
        if feas:
            best = (None, dr_all, df_all, sd_min, {})
    n_feas = sum(1 for x in tried if x[4])
    rec.update(n_stow_configs=len(tried), n_feasible_stow=n_feas,
               dr_fixed_noncontact_mm=round(dr_fixed * 1000, 1), df_fixed_mm=round(df_fixed * 1000, 1),
               sd_wrist_mm=round(sd_wrist * 1000, 2))
    if best is None:
        if tried:
            k, dr_all, df_all, sd_min, feas, ucfg = max(tried, key=lambda x: x[1])
            rec.update(status='no_feasible_stow', best_rack_mm=round(dr_all * 1000, 1),
                       best_floor_mm=round(df_all * 1000, 1), best_sd_mm=round(sd_min * 1000, 2))
        else:
            rec.update(status='no_feasible_stow')
    else:
        k, dr_all, df_all, sd_min, ucfg = best
        qf_best = set_fingers(qi, {**cfg0, **ucfg})
        try:
            arm.ff(qf_best)
            ff_ok = True
        except M.Unreachable as ex:
            ff_ok = False
        if not ff_ok:
            rec.update(status='ff_fail_at_best_stow', stow_cfg_idx=k)
            out.append(rec)
            print('cand', ri, 'ff fail at best stow', flush=True)
            continue
        lp = contact_lp(t, R, w, digits, combo)
        rec.update(status='PASS_GEOMETRY', stow_cfg_idx=k, stow_cfg=ucfg,
                   rack_mm=round(dr_all * 1000, 1), floor_mm=round(df_all * 1000, 1),
                   sd_min_noncontact_mm=round(sd_min * 1000, 2), lp=lp)
        print('PASS candidate', ri, rec['site_x'], rec['w_mm'], rec['rack_mm'], rec['lp']['lambda_'], flush=True)
    out.append(rec)
    print('cand', ri, rec['status'], rec.get('n_feasible_stow'), rec.get('best_rack_mm', rec.get('rack_mm')), flush=True)

json.dump(out, open(os.path.join(REG, 'orient_stow_refine.json'), 'w'), indent=1, default=float)
n_pass = sum(1 for o in out if o.get('status') == 'PASS_GEOMETRY')
print('candidates', len(out), 'passing geometry with stow', n_pass, flush=True)
