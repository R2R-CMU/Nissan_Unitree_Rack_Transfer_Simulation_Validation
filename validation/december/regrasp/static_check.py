"""MuJoCo calibration of the wrench LP: candidate pads held rigid (static world bodies) against the
standard collision hulls, gravity rotated into the part frame. Hold = part moves < 1 mm and < 1 deg in 1 s."""
import json, numpy as np, mujoco, sys
import capacity as C
from wlp import G
ROOT = C.ROOT
PADS = json.load(open('hand_pads.json'))
RPAD = {'thumb': 0.0130, 'index': 0.0120, 'middle': 0.0120}   # pad sphere radii from the model (thumb 13 mm, index/middle 12 mm)

_HULL = {}
def hull_union(part_id):
    if part_id not in _HULL:
        import glob, trimesh
        files = sorted(glob.glob(ROOT + '/parts/%s/collision_*.obj' % part_id))
        _HULL[part_id] = trimesh.util.concatenate([trimesh.load(f, force='mesh') for f in files])
    return _HULL[part_id]

def _ray_hits(tri, o, d):
    """Moller-Trumbore against all triangles (numpy). Returns list of (t, tri_index)."""
    v0, v1, v2 = tri[:, 0], tri[:, 1], tri[:, 2]
    e1, e2 = v1 - v0, v2 - v0
    h = np.cross(d, e2)
    a = np.einsum('ij,ij->i', e1, h)
    ok = np.abs(a) > 1e-12
    f = np.where(ok, 1.0/np.where(ok, a, 1), 0)
    s_ = o - v0
    u = f * np.einsum('ij,ij->i', s_, h)
    q = np.cross(s_, e1)
    v = f * (q @ d)
    t = f * np.einsum('ij,ij->i', e2, q)
    hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9)
    idx = np.nonzero(hit)[0]
    return list(zip(t[idx], idx))

def pad_centre(part_id, p, n, r):
    """Sphere centre resting on the collision hull: nearest surface hit to p along +/- n, offset r along the outward face normal."""
    mesh = hull_union(part_id)
    tri = mesh.triangles
    fnorm = mesh.face_normals
    best = None
    for s in (1., -1.):
        for t, i in _ray_hits(tri, p - 0.1*s*n, s*n):
            dist = abs(t - 0.1)
            if best is None or dist < best[0]:
                best = (dist, p - 0.1*s*n + t*s*n, fnorm[i])
    if best is None:
        return p - r*n, None
    _, loc, fn = best
    if fn @ n > 0:
        fn = -fn
    return loc + r*fn, float(best[0])

def build_xml(part_id, cand, pts_pad, g_p, friction_pad=(1.7, .015, .001), part_fric=(.65, .002, .0001)):
    part = C.PARTS[part_id]
    I = np.array(part['inertia_kg_m2'])
    fi = ' '.join('%.10g' % v for v in [I[0,0], I[1,1], I[2,2], I[0,1], I[0,2], I[1,2]])
    com = part['com_m']
    n = int(sum(1 for _ in range(0)))
    geoms = []
    import glob, os
    files = sorted(glob.glob(ROOT + '/parts/%s/collision_*.obj' % part_id))
    assets = ''.join('<mesh name="h%d" file="%s"/>' % (i, f) for i, f in enumerate(files))
    geoms = ''.join('<geom type="mesh" mesh="h%d" friction="%g %g %g" condim="4" density="0" contype="1" conaffinity="1"/>' % (i, *part_fric) for i in range(len(files)))
    pads = ''
    for k, (dig, p, r) in enumerate(pts_pad):
        pads += '<body name="pad%d" pos="%.6f %.6f %.6f"><geom type="sphere" size="%.5f" friction="%g %g %g" condim="4" contype="1" conaffinity="1"/></body>' % (k, p[0], p[1], p[2], r, *friction_pad)
    xml = f'''<mujoco><option gravity="{g_p[0]:.6f} {g_p[1]:.6f} {g_p[2]:.6f}" timestep="0.001" cone="elliptic" impratio="5" integrator="implicitfast"/>
<compiler meshdir="/"/>
<asset>{assets}</asset>
<worldbody>
<body name="part" pos="0 0 0"><freejoint/>
<inertial pos="{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}" mass="{part['mass_kg']}" fullinertia="{fi}"/>
{geoms}</body>
{pads}
</worldbody></mujoco>'''
    return xml

def holds(part_id, cand, g_p, seconds=1.0):
    pts = []
    for c in cand['contacts']:
        p = np.array(c['point_part_m']); n = np.array(c['normal_part']); n = n/np.linalg.norm(n)
        centre, _ = pad_centre(part_id, p, n, RPAD[c['digit']])
        pts.append((c['digit'], centre, RPAD[c['digit']]))
    xml = build_xml(part_id, cand, pts, g_p)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    bid = m.body('part').id
    # initial pose: identity
    d.qpos[:] = 0; d.qpos[3] = 1.0
    for _ in range(int(seconds/m.opt.timestep)):
        mujoco.mj_step(m, d)
    dp = np.linalg.norm(d.qpos[:3])
    ang = 2*np.degrees(np.arccos(np.clip(abs(d.qpos[3]), -1, 1)))
    return float(dp), float(ang)

if __name__ == '__main__':
    from scipy.spatial.transform import Rotation as Rot
    cap = json.load(open('capacity.json'))
    out = {}
    for part_id in ['part1', 'part2', 'part3']:
        L = json.load(open(C.LIB % part_id))
        rows = []
        Rs = C.quat2mat(C.SRC_Q[part_id])
        for cand, lib in zip(L['candidates'], cap['candidates'][part_id]):
            res = {}
            for tag, th in [('src', 0.0), ('turn+0.8', 0.8), ('turn+1.45', 1.45), ('turn-1.45', -1.45)]:
                g_p = (C.Ry(th) @ Rs).T @ np.array([0, 0, -G])
                dp, ang = holds(part_id, cand, g_p)
                res[tag] = dict(disp_mm=round(dp*1000, 2), rot_deg=round(ang, 2), holds=bool(dp < 1e-3 and ang < 1.0))
                lam = lib['sim_limit']['margins']
                res[tag]['lp_lambda'] = round(lam['src'] if tag == 'src' else None or 0, 3)
            rows.append(dict(id=cand['id'], sim=res, lp_src=lib['sim_limit']['margins']['src'], lp_turn_min=lib['sim_limit']['margins']['turn_min'], lp_sphere_min=lib['sim_limit']['margins']['sphere_min']))
            print(part_id, cand['id'], {k: (v['disp_mm'], v['rot_deg'], v['holds']) for k, v in res.items()}, 'LP src %.2f turnmin %.2f' % (lib['sim_limit']['margins']['src'], lib['sim_limit']['margins']['turn_min']), flush=True)
        out[part_id] = rows
    json.dump(out, open('static_check.json', 'w'), indent=1)
