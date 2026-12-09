"""Grasp candidates in the part frame (4x4: origin = pinch point, X = closing axis thumb->fingers, Z = approach).
own(): wall pinches. A surface point p with outward normal n and local wall thickness t gives the pinch point
p - n t/2; the thumb goes on either side (X = +-n); the approach Z is sampled at `angles` directions in the wall's
tangent plane. Collision in validate.trial decides which approaches clear the part (i.e. reach a free edge).
ggx(): GraspGen-X proposals for its `unitree_g1` (Dex3) description: pinch point = pose @ fingertip (0, 0, 0.07),
Z = pose Z (approach), X = pose X (closing); both thumb sides are tried because the two hand descriptions differ.
stable_poses(): resting poses of the scanned part on a plane (trimesh quasi-static estimate) with probability."""
import numpy as np, trimesh


def load(folder):
    v = trimesh.load(folder + '/visual.stl')
    if v.volume < 0: v.invert()
    return v


def frame(o, X, Z):
    X = X / np.linalg.norm(X); Z = Z - X * (Z @ X); Z /= np.linalg.norm(Z)
    F = np.eye(4); F[:3, :3] = np.c_[X, np.cross(Z, X), Z]; F[:3, 3] = o
    return F


def own(v, n_points=120, angles=12, seed=0):
    p, fi = trimesh.sample.sample_surface_even(v, n_points, seed=seed)
    nrm = v.face_normals[fi]
    loc, ri, _ = v.ray.intersects_location(p - nrm * 1e-4, -nrm, multiple_hits=False)
    t = np.full(len(p), np.nan); t[ri] = np.linalg.norm(loc - p[ri], axis=1)
    out = []
    for i in range(len(p)):
        if not np.isfinite(t[i]) or t[i] > .02: continue
        n = nrm[i]; c = p[i] - n * t[i] / 2
        a = np.cross(n, [1, 0, 0]) if abs(n[0]) < .9 else np.cross(n, [0, 1, 0]); a /= np.linalg.norm(a); b = np.cross(n, a)
        for k in range(angles):
            th = 2 * np.pi * k / angles; Z = np.cos(th) * a + np.sin(th) * b
            for s in (1, -1):
                out.append(dict(src='own', point=i, side=s, angle=k, T=frame(c, s * n, Z), wall_mm=round(t[i] * 1000, 1)))
    return out


def ggx(npz, v=None, depth=.075):
    """GraspGen-X proposals, semantic mapping: grasp point = pose @ (0, 0, depth) (config fingertip 0.07; the surface
    in its sweep box sits at a median 76.5 mm), Z = pose Z (approach), X = pose X (closing). With the mesh v, the
    point is snapped to the mid-plane of the wall crossed along +-X (nearest hit pair within 40 mm); proposals whose
    closing line misses the part are kept unsnapped (they will fail honestly). side=-1 (thumb toward -X ... per the
    gripper URDF the thumb sits at +X, so side=-1 puts ours there) and side=+1 are reported separately."""
    z = np.load(npz)
    out = []
    for i, (P, sc) in enumerate(zip(z['poses'].astype(float), z['scores'])):
        c = P[:3, :3] @ [0, 0, depth] + P[:3, 3]; X = P[:3, 0]; snapped = False
        if v is not None:
            hits = []
            for sgn in (1, -1):
                loc, _, _ = v.ray.intersects_location([c], [sgn * X])
                hits += [float((q - c) @ X) for q in loc if abs((q - c) @ X) < .04]
            hits = sorted(set(round(h, 6) for h in hits))
            # consecutive hits along the closing line bound material or air; keep pairs whose midpoint is inside
            pairs = [(a, b) for a, b in zip(hits, hits[1:]) if b - a < .02 and v.contains([c + X * (a + b) / 2])[0]]
            if pairs:
                a, b = min(pairs, key=lambda ab: abs(ab[0] + ab[1]))
                c = c + X * (a + b) / 2; snapped = True
        for s in (1, -1):
            out.append(dict(src='ggx', point=i, side=s, score=float(sc), snapped=snapped, T=frame(c, s * X, P[:3, 2])))
    return out


def stable_poses(v, n=4):
    T, prob = trimesh.poses.compute_stable_poses(v, n_samples=3, threshold=0.0)
    keep = np.argsort(-prob)[:n]
    out = []
    for k in keep:
        R = T[k].copy(); R[2, 3] += .003        # 3 mm above the table, let it settle
        out.append((R, float(prob[k])))
    return out


def ggx_palm(npz):
    """GraspGen-X proposals mapped by aligning palms: the gripper frame of `unitree_g1` holds its palm at the URDF
    world_joint (xyz .07 0 .02, rpy pi/2 0 pi); our palm sits in our wrist frame at (0.0415, -0.003, 0) with the same
    axes (fingers +x, palm face +y). Returns our WRIST pose in the part frame (validate.trial(..., wrist=True))."""
    from scipy.spatial.transform import Rotation as R
    Tw = np.eye(4); Tw[:3, :3] = R.from_euler('xyz', [np.pi / 2, 0, np.pi]).as_matrix(); Tw[:3, 3] = [.07, 0, .02]
    Pw = np.eye(4); Pw[:3, 3] = [.0415, -.003, 0]
    z = np.load(npz)
    return [dict(src='ggxpalm', point=i, side=0, score=float(sc), T=P @ Tw @ np.linalg.inv(Pw), wrist=True)
            for i, (P, sc) in enumerate(zip(z['poses'].astype(float), z['scores']))]
