"""Wrench-feasibility LP for multi-contact grasps, part frame (numpy + scipy HiGHS).

Contact variables per contact i: fn (>=0 along inward normal n), ft1, ft2 (tangential), tau_n (torsion).
Force on part F = fn*n + ft1*t1 + ft2*t2. Torsion tau_n is in the wrench but loads no joint row
(its joint-space Jacobian term is not available in hand_pads.json), so joint limits are optimistic
with respect to torsional friction. Callers that need a strict bound should zero torsion.

Joint limits are per DIGIT: for each digit d and joint j, |sum_{i in d} (A_i F_i)_j| <= T_j.
Contacts of different digits do not share torque budget.
"""
import numpy as np
from scipy.optimize import linprog

G = 9.81


class LPError(RuntimeError):
    pass


def tangents(n):
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n)
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    t1 = np.cross(n, a)
    t1 /= np.linalg.norm(t1)
    return n, t1, np.cross(n, t1)


def build(contacts, p_ref, K=16):
    """Return (Wc, Ub, bu, nv). Wc: 6 x nv wrench columns. Ub x <= bu the inequality system.

    contacts: dicts with p (part frame), n (inward normal, part frame), mu, mu_t, and optional
    A (k x 3 joint-torque map: tau = A @ F_part) with T (k joint limits) and digit (group key).
    Joint constraints are grouped by digit; contacts without a digit each form their own group.
    """
    N = len(contacts)
    nv = 4 * N
    Wc = np.zeros((6, nv))
    Ub, bu = [], []
    groups = {}
    for i, c in enumerate(contacts):
        n, t1, t2 = tangents(c["n"])
        r = np.asarray(c["p"], float) - p_ref
        for k, vec in enumerate([n, t1, t2]):
            Wc[:3, 4 * i + k] = vec
            Wc[3:, 4 * i + k] = np.cross(r, vec)
        Wc[3:, 4 * i + 3] = n
        mu = c["mu"] * np.cos(np.pi / K)  # inscribed polygon: conservative
        for kk in range(K):
            th = 2 * np.pi * kk / K
            row = np.zeros(nv)
            row[4 * i + 1] = np.cos(th)
            row[4 * i + 2] = np.sin(th)
            row[4 * i] = -mu
            Ub.append(row)
            bu.append(0.0)
        for s in (1, -1):
            row = np.zeros(nv)
            row[4 * i + 3] = s
            row[4 * i] = -c["mu_t"]
            Ub.append(row)
            bu.append(0.0)
        if c.get("A") is not None:
            key = c.get("digit") if c.get("digit") is not None else ("contact", i)
            groups.setdefault(key, {"M": [], "T": None})
            A = np.asarray(c["A"], float)
            M = np.column_stack([A @ n, A @ t1, A @ t2])  # k x 3
            full = np.zeros((A.shape[0], nv))
            full[:, 4 * i:4 * i + 3] = M
            groups[key]["M"].append(full)
            T = np.asarray(c["T"], float)
            if groups[key]["T"] is None or groups[key]["M"][0].shape[0] != A.shape[0]:
                if groups[key]["T"] is not None:
                    raise LPError("inconsistent joint count within digit %r" % (key,))
                groups[key]["T"] = T
            elif not np.allclose(groups[key]["T"], T):
                raise LPError("inconsistent joint limits within digit %r" % (key,))
        if c.get("Nmax") is not None:
            row = np.zeros(nv)
            row[4 * i] = 1.0
            Ub.append(row)
            bu.append(c["Nmax"])
    for key, g in groups.items():
        Mg = np.sum(g["M"], axis=0)  # k x nv, sum over the digit's contacts
        for j in range(Mg.shape[0]):
            for s in (1, -1):
                Ub.append(s * Mg[j])
                bu.append(g["T"][j])
    return Wc, np.array(Ub).reshape(-1, nv), np.array(bu, float), nv


def max_scale(contacts, p_ref, target, K=16):
    """Max s >= 0 with sum of contact wrenches = s * target. Returns (s, status, forces).

    Raises LPError on any non-optimal HiGHS status (s=0 is always feasible, so anything but
    status 0 is a modelling error and must not be read as zero capacity).
    """
    Wc, Ub, bu, nv = build(contacts, p_ref, K)
    Aeq = np.column_stack([Wc, -np.asarray(target, float)])
    Ub = np.column_stack([Ub, np.zeros(Ub.shape[0])])
    bounds = [(0, None) if k % 4 == 0 else (None, None) for k in range(nv)] + [(0, None)]
    c = np.zeros(nv + 1)
    c[-1] = -1.0
    res = linprog(c, A_ub=Ub, b_ub=bu, A_eq=Aeq, b_eq=np.zeros(6), bounds=bounds, method="highs")
    if res.status != 0:
        raise LPError("LP status %d: %s" % (res.status, res.message))
    return float(res.x[-1]), int(res.status), res.x[:-1]


def gravity_target(mass, com, p_ref, g_part):
    """Wrench the contacts must supply to hold the part against gravity g_part (part frame, m/s^2).

    g_part must already be expressed in the part frame: g_part = R_wp.T @ g_world, where R_wp maps
    part coordinates to world.
    """
    F = mass * np.asarray(g_part, float)
    return -np.concatenate([F, np.cross(np.asarray(com, float) - p_ref, F)])
