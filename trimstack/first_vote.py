"""Multi-frame vote for the first head estimate (dev flag observe_frames, default 1 = off; NOTES 55.17, 55.17a).

Pure functions only: no simulator, no truth. A frame result is a 4x4 pose of the part in the rack frame (the policy's
estimated pose: inverse(camera pose of that frame) @ camera-to-part pose) or None when the per-frame estimator refused.

Compatibility of two frames: relative rotation (angle of R_a^T R_b) at most ROT_LIM_DEG and translation distance at
most TRANS_LIM_M. The chosen cluster is a clique: every pair of its members is compatible (55.17a item 3). It is
accepted only when it is a strict majority of the frames of the group. Output (55.17a item 4): PRIMARY the mean of the
clique (translation mean, rotation chordal mean on SO(3)); COMPARISON the medoid of the clique.
"""
import numpy as np
from scipy.spatial.transform import Rotation

ROT_LIM_DEG = 1.7      # NOTES 55.17b: p99 of relative rotation of good-frame pairs (design set), rounded up to 0.1 deg
TRANS_LIM_M = .012     # 55.17 item 4 (design set: pairwise translation p99 10.8 mm)
TICK_SPACING = 100     # ticks (ms): the engine's depth-frame cadence (k % 100 == 0 on walking and shelf frames)
MAX_FRAMES = 9


def vote_ticks(observe_at, n):
    """Ticks of the 2n frames of the two groups: observe_at + 100 j, j = 0 .. 2n-1 (group 1 = first n)."""
    n = int(n)
    if not 1 <= n <= MAX_FRAMES:
        raise ValueError('observe_frames must be 1 to %d' % MAX_FRAMES)
    if n == 1:
        return [observe_at]
    return [observe_at + TICK_SPACING * j for j in range(2 * n)]


def rot_deg(A, B):
    """Relative rotation angle (deg) between two 4x4 or 3x3 poses: angle of R_A^T R_B."""
    RA = np.asarray(A)[:3, :3]
    RB = np.asarray(B)[:3, :3]
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(RA.T @ RB).as_rotvec())))


def trans_m(A, B):
    return float(np.linalg.norm(np.asarray(A)[:3, 3] - np.asarray(B)[:3, 3]))


def compatible(A, B, rot_lim=ROT_LIM_DEG, trans_lim=TRANS_LIM_M):
    return rot_deg(A, B) <= rot_lim and trans_m(A, B) <= trans_lim


def clique_from(i, valid, poses, rot_lim, trans_lim):
    """Greedy clique grown from frame i: add compatible frames in ascending index order, each checked against all
    members already in the clique (so the result is pairwise compatible)."""
    members = [i]
    for j in valid:
        if j == i:
            continue
        if all(compatible(poses[j], poses[m], rot_lim, trans_lim) for m in members):
            members.append(j)
    return sorted(members)


def chordal_mean(Rs):
    """Rotation nearest to the mean of the matrices (SVD projection onto SO(3))."""
    M = np.mean(np.asarray(Rs), axis=0)
    U, _, Vt = np.linalg.svd(M)
    D = np.diag([1., 1., np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def mean_pose(poses, members):
    """Primary output (55.17a item 4): translation mean and chordal rotation mean of the members."""
    t = np.mean([np.asarray(poses[m])[:3, 3] for m in members], axis=0)
    R = chordal_mean([np.asarray(poses[m])[:3, :3] for m in members])
    A = np.eye(4)
    A[:3, :3] = R
    A[:3, 3] = t
    return A


def medoid(poses, members, rot_lim=ROT_LIM_DEG, trans_lim=TRANS_LIM_M):
    """Comparison output: the member with the smallest summed scaled distance to the others."""
    def dist(a, b):
        return max(rot_deg(poses[a], poses[b]) / rot_lim, trans_m(poses[a], poses[b]) / trans_lim)
    return min(members, key=lambda a: (sum(dist(a, b) for b in members), a))


def decide(poses, n, rot_lim=ROT_LIM_DEG, trans_lim=TRANS_LIM_M):
    """Vote over one group of n frames (poses: list of n entries, 4x4 array or None for a refusal).

    Returns a dict: decided, reason, size (largest clique), n, sizes (all clique sizes, descending), members,
    index (medoid, the comparison output), mean (4x4, the primary output, or None), spread_rot_deg and
    spread_trans_mm (maximum pairwise values inside the chosen clique, per axis in spread_axis_mm).
    The clique is grown greedily from every valid frame; the largest greedy clique wins (ties: the lower index). Accepted only when its size
    is a strict majority of the group (size > n / 2).
    """
    if len(poses) != n:
        raise ValueError('poses must have one entry per frame')
    valid = [i for i, P in enumerate(poses) if P is not None]
    out = dict(decided=False, reason='vote: no majority', size=0, n=int(n), sizes=[], members=[], index=None,
               mean=None, spread_rot_deg=None, spread_trans_mm=None, spread_axis_mm=None)
    if not valid:
        out['reason'] = 'vote: no accepted frame'
        return out
    cliques = {i: clique_from(i, valid, poses, rot_lim, trans_lim) for i in valid}
    best = max(valid, key=lambda i: (len(cliques[i]), -i))
    members = cliques[best]
    out['size'] = len(members)
    out['sizes'] = sorted((len(c) for c in cliques.values()), reverse=True)
    out['members'] = members
    if len(members) * 2 <= n:
        return out
    rots = [rot_deg(poses[a], poses[b]) for a in members for b in members if a < b] or [0.]
    dt = [np.asarray(poses[a])[:3, 3] - np.asarray(poses[b])[:3, 3] for a in members for b in members if a < b]
    axis = np.max(np.abs(np.asarray(dt)), axis=0) * 1000 if dt else np.zeros(3)
    max_pair_mm = 1000 * max((float(np.linalg.norm(v)) for v in dt), default=0.)
    out.update(decided=True, reason='vote: strict majority', index=int(medoid(poses, members, rot_lim, trans_lim)),
               mean=mean_pose(poses, members), spread_rot_deg=round(float(max(rots)), 3),
               spread_trans_mm=round(max_pair_mm, 3),
               spread_axis_mm=[round(float(v), 3) for v in axis])
    return out
