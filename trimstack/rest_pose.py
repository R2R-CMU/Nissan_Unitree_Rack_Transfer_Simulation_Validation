"""Rest-pose selection for the head registration (dev flag rest_select, default off; NOTES 55.4 and 55.7).

The rest set is computed from nominal design data only: the source rack boxes marked as contact, the slot geometry,
the part's collision meshes, mass and inertia (workcell scene.json and the part CAD files). It is computed before a run
starts (the engine passes it into the job), cached by a sha256 of those inputs and the settle settings, and never reads
a run folder, a scene state or truth (test_rest_pose.py checks this).

Rule R2: a candidate is consistent with a rest class when its world roll and height lie within a tolerance of that
class; the tolerance is derived per candidate from its own observability sigmas and the ASSUMED mounting amplitudes.
Rest distance is never a cost term and never clamps a pose.
"""
import hashlib
import json
from functools import lru_cache
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from . import vision as V

MOUNT_ROLL_DEG = 0.5            # ASSUMED camera mounting amplitude, roll (uniform per axis; NOTES 55.4)
MOUNT_Z_M = 0.003               # ASSUMED camera mounting amplitude, height
SETTLE_STARTS = 24
SETTLE_SEED = 7
SETTLE_FRICTION = (0.4, 0.6, 0.8)   # ASSUMED material spread for the settle
SETTLE_S = 2.0
SETTLE_SPEED = 0.01
ROLLS = list(range(-8, 9))      # start roll grid (deg, about the part x axis)
DZ_MM = [-6, -3, 0, 3, 6]       # start height grid (mm)
SETTLE_VERSION = 'r2-2'   # r2-2: scene.json sizes are full extents; MuJoCo box sizes are half-extents


def _slot_entry(scene, slot):
    for r in scene['racks']:
        for s in r['slots']:
            if s['id'] == slot:
                return s, r
    raise ValueError('unknown slot %s' % slot)


def rest_supported(root, slot):
    """False for hang slots (not supported by rule R2; NOTES 55.7)."""
    scene = json.loads(Path(root, 'scene.json').read_text())
    s, _ = _slot_entry(scene, slot)
    return s.get('mode') != 'hang'


def _inputs(root, slot):
    """Nominal design inputs for one slot: scene slot and rack, part CAD description, collision file hashes."""
    root = Path(root)
    scene = json.loads(Path(root, 'scene.json').read_text())
    s, rack = _slot_entry(scene, slot)
    part = [p for p in scene['parts'] if p['id'] == s['part']][0]
    files = []
    for f in part['collision']:
        files.append((f, hashlib.sha256(Path(root, f).read_bytes()).hexdigest()))
    return dict(slot=s, rack_id=rack['id'], rack_geoms=rack['geoms'], rack_pos=rack['pos'], part=part,
                collision=files)


def rest_key(root, slot, fric=SETTLE_FRICTION):
    """sha256 over the nominal inputs and the settle settings (cache key)."""
    inp = _inputs(root, slot)
    blob = json.dumps(dict(slot=inp['slot'], rack_id=inp['rack_id'], rack_geoms=inp['rack_geoms'],
                           rack_pos=inp['rack_pos'], part={k: inp['part'][k] for k in
                           ('size_m', 'mass_kg', 'com_m', 'inertia_kg_m2', 'id')}, collision=inp['collision'],
                           settle=[SETTLE_VERSION, SETTLE_STARTS, SETTLE_SEED, list(fric), SETTLE_S, SETTLE_SPEED,
                                   ROLLS, DZ_MM, MOUNT_ROLL_DEG, MOUNT_Z_M]), sort_keys=True)
    return hashlib.sha256(blob.encode()).hexdigest()


def _settle_model(root, inp, fric):
    import mujoco as mj
    part = inp['part']
    rootp = Path(root)
    meshes, geoms = [], []
    for j, (f, _) in enumerate(inp['collision']):
        meshes.append('<mesh name="c%d" file="%s"/>' % (j, str((rootp / f).resolve())))
        geoms.append('<geom name="pc%d" type="mesh" mesh="c%d" friction="%s .003 .0002" solref=".006 1" solimp=".95 .99 .0005"/>' % (j, j, fric))
    boxes = []
    for i, g in enumerate(inp['rack_geoms']):
        if not g.get('contact', False):
            continue
        boxes.append('<geom name="r%d" type="box" pos="%s" size="%s" quat="%s" friction="%s .003 .0002" solref=".006 1" solimp=".95 .99 .0005"/>' % (
            i, ' '.join(map(str, g['pos'])), ' '.join(str(v / 2) for v in g['size']), ' '.join(map(str, g['quat'])), fric))
    I = part['inertia_kg_m2']
    xml = f'''<mujoco model="rest">
<compiler angle="radian"/>
<option timestep=".001" integrator="implicitfast" solver="Newton" iterations="50" cone="elliptic" impratio="5" gravity="0 0 -9.81"/>
<asset>{''.join(meshes)}</asset>
<worldbody>
<geom name="floor" type="plane" size="3 3 .1" pos="0 0 0" friction="{fric} .003 .0002"/>
<body name="rack">{''.join(boxes)}</body>
<body name="part" pos="0 0 0"><freejoint/>
<inertial pos="{' '.join(map(str, part['com_m']))}" mass="{part['mass_kg']}" fullinertia="{I[0][0]} {I[1][1]} {I[2][2]} {I[0][1]} {I[0][2]} {I[1][2]}"/>
{''.join(geoms)}
</body></worldbody></mujoco>'''
    return mj.MjModel.from_xml_string(xml)


_CACHE = {}


def merge_classes(items):
    """Merge rest classes the rule cannot tell apart (centres within 2 x mounting amplitude in roll and height).
    items: (roll_deg, z_m, count). Returns a tuple (roll_deg, z_m, count), most frequent first."""
    merged = []
    for roll, z, n in sorted(items, key=lambda t: -t[2]):
        for m in merged:
            if abs(roll - m[0]) <= 2 * MOUNT_ROLL_DEG and abs(z - m[1]) <= 2 * MOUNT_Z_M:
                m[2] += n
                break
        else:
            merged.append([roll, z, n])
    return tuple((m[0], m[1], m[2]) for m in merged)


def rest_set(root, slot):
    """Settled rest classes of one part in one slot: tuple of (roll_deg, z_m, count), most frequent first.
    Computed from nominal design data only, cached by rest_key."""
    key = rest_key(root, slot)
    if key in _CACHE:
        return _CACHE[key]
    import mujoco as mj
    inp = _inputs(root, slot)
    s = inp['slot']
    rng = np.random.default_rng(SETTLE_SEED)
    counts = {}
    zc = s['floor_m'] + inp['part']['size_m'][2] / 2
    for fric in SETTLE_FRICTION:
        model = _settle_model(root, inp, fric)
        for _ in range(SETTLE_STARTS):
            pos = [inp['rack_pos'][0] + rng.uniform(-.01, .01), s['pos'][1] + rng.uniform(-.008, .008), zc + rng.uniform(0, .02)]
            q = Rotation.from_rotvec(rng.uniform(-np.radians(6), np.radians(6), 3)).as_quat()
            d = mj.MjData(model)
            d.qpos[:3] = pos
            d.qpos[3:7] = [q[3], q[0], q[1], q[2]]
            for _ in range(int(SETTLE_S / .001)):
                mj.mj_step(model, d)
            if np.linalg.norm(d.qvel) >= SETTLE_SPEED:
                continue       # not settled in the time allowed: not a rest pose
            qq = d.qpos[3:7]
            R = Rotation.from_quat([qq[1], qq[2], qq[3], qq[0]]).as_matrix()
            k = (round(float(np.degrees(np.arctan2(R[2, 1], R[2, 2]))), 2), round(float(d.qpos[2]), 4))
            counts[k] = counts.get(k, 0) + 1
    out = merge_classes([(k[0], k[1], n) for k, n in counts.items()])
    _CACHE[key] = out
    return out


def _heads(P, path, s, p):
    """Grid of registration starts (same local solver as vision._fit, starts exposed). Returns all heads."""
    Vc, N, tree = V._cad(path)
    Q = P[np.linspace(0, len(P) - 1, min(len(P), 620)).astype(int)]
    l, w, h = np.asarray(p['size_m'])
    _, yc, _ = s['pos']
    tx = np.percentile(P[:, 0], .25) + l / 2
    half = s['size'][1] / 2
    floor = s['floor_m']
    heads = []
    for roll in ROLLS:
        R0 = Rotation.from_euler('x', roll, degrees=True).as_matrix()
        Q0 = Vc[::15] @ R0.T
        left = Q0[Q0[:, 0] < (np.percentile(Q[:, 0], 99) - tx + .002), 1]
        if not len(left):
            continue
        guess = np.median(Q[:, 1]) - np.median(left)
        lo = yc - half - Q0[:, 1].min(); hi = yc + half - Q0[:, 1].max()
        ty = np.clip(guess, min(lo, hi), max(lo, hi))
        gap = max(0., (s['size'][1] - w) / 2)
        for dz in DZ_MM:
            for t in [ty, yc, yc - gap, yc + gap]:
                x = np.array([tx, t, floor - Q0[:, 2].min() + dz / 1000])
                R = R0.copy()
                for step in range(17):
                    A = (Q - x) @ R
                    dist, j = tree.query(A)
                    B = Vc[j]; normals = N[j] @ R.T
                    pred = B @ R.T + x; delta = Q - pred
                    J = np.column_stack([normals, np.cross(pred - x, normals)])
                    err = np.einsum('ij,ij->i', normals, delta)
                    W = 1 / (1 + (dist / (.008 if step < 5 else .003)) ** 2)
                    damping = np.diag([.18, .18, .18, .003, .007, .007])
                    dx = np.linalg.solve(J.T @ (J * W[:, None]) + damping, J.T @ (err * W))
                    x = x + np.clip(dx[:3], -.006, .006)
                    R = Rotation.from_rotvec(np.clip(dx[3:], -.045, .045)).as_matrix() @ R
                    if np.linalg.norm(dx[:3]) < .00002 and np.linalg.norm(dx[3:]) < .0002:
                        break
                dist, j = tree.query((Q - x) @ R)
                bounds = Vc[::10] @ R.T + x
                side = max(0., np.max(abs(bounds[:, 1] - yc)) - half)
                floor_err = abs(bounds[:, 2].min() - floor)
                ceiling = max(0., np.max(bounds[:, 2]) - s['floor_m'] - s['size'][2])
                tilt = np.linalg.norm(R[1:, 0])
                score = (np.mean(np.minimum(dist, .008)) + .35 * floor_err + .65 * (side + ceiling) + .002 * tilt)
                A4 = np.eye(4); A4[:3, :3] = R; A4[:3, 3] = x
                heads.append(dict(score=float(score), A=A4, inlier=float((dist < .003).mean()),
                                  median_mm=float(np.median(dist) * 1000), side_mm=float(side * 1000),
                                  support_mm=float(floor_err * 1000), top_mm=float(ceiling * 1000)))
    return heads


def _distinct(heads, tol_deg=1., tol_mm=2.):
    reps = []
    for h in sorted(heads, key=lambda h: h['score']):
        for r in reps:
            dR = Rotation.from_matrix(r['A'][:3, :3].T @ h['A'][:3, :3]).magnitude() * 180 / np.pi
            if dR < tol_deg and np.linalg.norm(r['A'][:3, 3] - h['A'][:3, 3]) * 1000 < tol_mm:
                break
        else:
            reps.append(h)
    return reps


def world_roll_z(T_rp):
    R = T_rp[:3, :3]
    return float(np.degrees(np.arctan2(R[2, 1], R[2, 2]))), float(T_rp[2, 3])


def rule_R2(cands, rest):
    """cands: list of dicts with T (rack-frame part pose), score, gate (bool), sig_rot (deg), sig_z (mm).
    rest: tuple from rest_set. Returns (decision, chosen candidate or None, reason, classes_hit).
    Tolerance per candidate: 2 * sqrt(sigma^2 + mounting_sd^2), mounting_sd = amplitude / sqrt(3)."""
    hits = {}
    for c in cands:
        roll, z = world_roll_z(c['T'])
        tol_r = 2 * np.sqrt(c['sig_rot'] ** 2 + (MOUNT_ROLL_DEG / np.sqrt(3)) ** 2)
        tol_z = 2 * np.sqrt(c['sig_z'] ** 2 + ((MOUNT_Z_M * 1000) / np.sqrt(3)) ** 2)   # mm
        for i, (r0, z0_m, _) in enumerate(rest):
            if abs(roll - r0) <= tol_r and abs(z * 1000 - z0_m * 1000) <= tol_z:
                hits.setdefault(i, []).append(c)
    if not hits:
        return 'refuse', None, 'no rest pose', []
    if len(hits) > 1:
        return 'refuse', None, 'two rest poses', sorted(hits)
    (i, lst), = hits.items()
    gated = [c for c in lst if c['gate']]
    if not gated:
        return 'refuse', None, 'rest pose consistent, gates refused', [i]
    best = min(gated, key=lambda c: c['score'])
    return 'accept', best, 'rest pose %d' % i, [i]


def estimate_rest(rgb, depth_m, spec, rest):
    """Head registration with the wide start grid and rule R2. Same return shape as vision.estimate.
    Refusal reasons start with 'rest:' (no rest pose, two rest poses, rest gates refused) or are split/other refusals."""
    tic = perf_counter()
    base = dict(ok=False, T_camera_part=None, confidence=0., frame_s=float(spec['frame_s']), source='G1 head',
                method='depth CAD registration (rest select)' if depth_m is not None else 'RGB edges')

    def done(reason, **extra):
        return dict(base, reason=reason, elapsed_ms=round((perf_counter() - tic) * 1000, 3), **extra)
    age = float(spec['now_s']) - float(spec['frame_s'])
    if not 0 <= age <= .150:
        return done('stale frame')
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        return done('malformed camera image')
    if depth_m is None:
        return done('RGB alone cannot certify insertion depth')
    if depth_m.shape != rgb.shape[:2]:
        return done('unaligned depth')
    s, p, path, T = V._inputs(spec)
    K = np.asarray(spec.get('K', V.intrinsics(rgb.shape[:2])))
    if V._roi(rgb.shape[:2], s, T, K) is None:
        return done('slot out of view')
    _, P = V.mask_points(rgb, depth_m, s, T, K, 0.)
    if len(P) < 70:
        return done('insufficient visible surface')
    Vc, N, tree = V._cad(path)
    Q = P[np.linspace(0, len(P) - 1, min(len(P), 620)).astype(int)]
    reps = _distinct(_heads(P, path, s, p))
    cam_T = np.asarray(spec['T_camera_rack'], float)
    cands = []
    for h in reps:
        Trp = np.linalg.inv(cam_T) @ (T @ h['A'])
        roll, z = world_roll_z(Trp)
        near = any(abs(roll - r0) <= 2 * MOUNT_ROLL_DEG + 2 and abs(z - z0) <= 0.01 for r0, z0, _ in rest)
        if near:
            obs = V._observability(Q, h['A'][:3, 3], h['A'][:3, :3], Vc, N, tree)
            conf = h['inlier'] * np.exp(-.2 * h['median_mm'] - .08 * h['support_mm'])
            gate = bool(conf >= .45 and max(h['side_mm'], h['top_mm']) <= 2.5 and h['support_mm'] <= 4.5
                        and obs['sigma_y_mm'] <= V.OBS_SIGMA_Y_MM)
            sig_rot, sig_z = obs['sigma_rot_deg'], obs['sigma_z_mm']
        else:
            gate, sig_rot, sig_z = False, 0., 0.
        cands.append(dict(T=Trp, score=h['score'], gate=gate, sig_rot=sig_rot, sig_z=sig_z, head=h))
    dec, best, why, hits = rule_R2(cands, rest)
    split = V._split_disagreement_mm(P, path, s, p)
    rest_info = dict(decision=dec, reason=why, classes=hits, solutions=len(reps), split_mm=split)
    if best is None:
        return done('rest: ' + why, rest=rest_info)
    if split is None or split > V.OBS_SPLIT_MM:
        return done('split refused: policy split check', rest=rest_info)
    h = best['head']
    out = dict(base, rest=rest_info, ok=True, T_camera_part=(cam_T @ best['T']).tolist(),
               confidence=round(float(h['inlier'] * np.exp(-.2 * h['median_mm'] - .08 * h['support_mm'])), 5),
               median_mm=h['median_mm'], inlier_fraction=h['inlier'], support_error_mm=h['support_mm'],
               side_error_mm=h['side_mm'], top_error_mm=h['top_mm'], points=int(len(P)), wall_band_m=0.,
               split_mm=split, reason='registered', elapsed_ms=round((perf_counter() - tic) * 1000, 3))
    return out
