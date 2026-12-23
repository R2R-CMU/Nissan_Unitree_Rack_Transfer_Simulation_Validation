"""Shared evaluation for the raise: grip moment about the grip, support/CoM balance, joint margins and rates.
Kinematic and quasi-static only; no integration of the robot. Used by plan_raise.py and by the route check."""
import math
import numpy as np
import mujoco as mj
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as Rot
import raise_core as RC

NON_ROBOT = ('world', 'source_cart', 'target_cart')

def grip_point(C, base7, arm7=RC.CARRY_ARM, waist2=RC.CARRY_WAIST, pitch=RC.CARRY_PITCH):
    """Grip centre in the wrist frame: mean of the part-to-hand contact points at the carry posture (mj_forward only)."""
    C.set_state(base7, arm7, waist2, pitch)
    m, d = C.m, C.d
    mj.mj_forward(m, d)
    pts = []
    for i in range(d.ncon):
        c = d.contact[i]
        b1 = m.body(m.geom_bodyid[c.geom1]).name; b2 = m.body(m.geom_bodyid[c.geom2]).name
        if RC.PART_BODY in (b1, b2) and any(s in (b1 + b2) for s in ('right_hand',)):
            pts.append(c.pos.copy())
    if not pts:
        raise RuntimeError('no part-hand contacts at the carry posture')
    g_world = np.mean(pts, axis=0)
    Tinv = np.linalg.inv(C.T_hand)
    return (Tinv @ np.append(g_world, 1))[:3], len(pts)

def part_frame(C):
    m, d = C.m, C.d
    p = C.part
    return d.xipos[p].copy(), d.ximat[p].reshape(3, 3).copy()

def robot_com(C):
    m, d = C.m, C.d
    if not hasattr(C, '_robot_bodies'):
        C._robot_bodies = [b for b in range(1, m.nbody) if m.body(b).name not in NON_ROBOT and not m.body(b).name.startswith('part_S')]
    mass = m.body_mass[C._robot_bodies]
    com = (mass[:, None] * d.xipos[C._robot_bodies]).sum(0)
    tot = mass.sum()
    # the carried part is a separate body (part_S15), include it in the whole-body CoM
    com = com + m.body_mass[C.part] * d.xipos[C.part]
    tot = tot + m.body_mass[C.part]
    return com / tot, tot

def support_hull(C):
    """2D convex hull of the sole points of both feet (points within 6 mm of the lowest foot point)."""
    m, d = C.m, C.d
    pts = []
    for bn in ('left_ankle_roll_link', 'right_ankle_roll_link'):
        b = m.body(bn).id
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b or not m.geom_contype[g]:
                continue
            if m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
                dat = m.geom_dataid[g]; va, nv = m.mesh_vertadr[dat], m.mesh_vertnum[dat]
                V = m.mesh_vert[va:va + nv]
                W = d.geom_xpos[g] + (d.geom_xmat[g].reshape(3, 3) @ V.T).T
                pts.append(W)
            else:
                pts.append(d.geom_xpos[g][None, :])
    P = np.vstack(pts)
    zmin = P[:, 2].min()
    S = P[P[:, 2] < zmin + 0.006][:, :2]
    hull = ConvexHull(S)
    return S[hull.vertices]

def hull_margin(hull_xy, p):
    """Signed distance from p to the polygon boundary (positive inside)."""
    # hull_xy in CCW order from scipy ConvexHull
    best = 1e9
    n = len(hull_xy)
    inside = True
    for i in range(n):
        a = hull_xy[i]; b = hull_xy[(i + 1) % n]
        e = b - a; L = np.linalg.norm(e)
        nrm = np.array([e[1], -e[0]]) / L            # outward normal for CCW polygon
        dist = np.dot(p - a, nrm)
        if dist > 0:
            inside = False
        best = min(best, abs(dist))
    return (best if inside else -best)

def moment_about_grip(C, g_h, pos_hist, rot_hist, dt):
    """Gravity + inertial moment of the part about the grip, expressed in the hand frame, per sample.
    pos_hist: part COM world positions, rot_hist: part rotation matrices, hand_T list in C.hand_hist."""
    m = C.m
    mass = m.body_mass[C.part]
    I_body = m.body_inertia[C.part]
    iq = m.body_iquat[C.part]
    R_iq = Rot.from_quat([iq[1], iq[2], iq[3], iq[0]]).as_matrix()
    Ip = np.diag(I_body)     # principal inertia; the body frame (ximat) already includes body_iquat
    out = []
    n = len(pos_hist)
    for k in range(n):
        Th = C.hand_hist[k]
        grip_w = Th[:3, :3] @ g_h + Th[:3, 3]
        c = pos_hist[k]
        r = c - grip_w
        acc = np.zeros(3); alpha = np.zeros(3)
        if 0 < k < n - 1:
            acc = (pos_hist[k + 1] - 2 * pos_hist[k] + pos_hist[k - 1]) / dt ** 2
            Rk = Rot.from_matrix(rot_hist[k]); Rp = Rot.from_matrix(rot_hist[k - 1]); Rn = Rot.from_matrix(rot_hist[k + 1])
            wprev = (Rk * Rp.inv()).as_rotvec() / dt        # world-frame angular velocity, backward
            wnext = (Rn * Rk.inv()).as_rotvec() / dt        # forward
            alpha = (wnext - wprev) / dt
        Iw = rot_hist[k] @ Ip @ rot_hist[k].T   # rot_hist is ximat (includes body_iquat); inertia in body axes
        M_w = np.cross(r, mass * (np.array([0, 0, -G]) - acc)) - Iw @ alpha
        M_h = Th[:3, :3].T @ M_w
        out.append(M_h)
    return np.array(out)

G = 9.81
