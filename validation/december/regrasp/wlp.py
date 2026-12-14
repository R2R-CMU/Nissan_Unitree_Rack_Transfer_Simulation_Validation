"""Wrench-feasibility LP for multi-contact grasps (part frame). numpy + scipy linprog (HiGHS)."""
import numpy as np
from scipy.optimize import linprog

G = 9.81
last_status = None

def tangents(n):
    n = np.asarray(n, float); n = n / np.linalg.norm(n)
    a = np.array([1., 0, 0]) if abs(n[0]) < .9 else np.array([0, 1., 0])
    t1 = np.cross(n, a); t1 /= np.linalg.norm(t1)
    return n, t1, np.cross(n, t1)

def build(contacts, p_ref, K=16):
    """Variables per contact: fn (>=0), ft1, ft2, tau_n.  Force on part F = fn*n + ft1*t1 + ft2*t2, n = inward normal.
    Returns Ub,bu (inequalities, no scale variable) and Mcols: per-variable 6-wrench columns."""
    N = len(contacts); nv = 4*N
    Wc = np.zeros((6, nv))
    Ub, bu = [], []
    for i, c in enumerate(contacts):
        n, t1, t2 = tangents(c['n'])
        r = np.asarray(c['p']) - p_ref
        for k, vec in enumerate([n, t1, t2]):
            Wc[:3, 4*i+k] = vec
            Wc[3:, 4*i+k] = np.cross(r, vec)
        Wc[3:, 4*i+3] = n
        mu = c['mu']*np.cos(np.pi/K)          # inscribed polygon: conservative
        for kk in range(K):
            th = 2*np.pi*kk/K
            row = np.zeros(nv); row[4*i+1] = np.cos(th); row[4*i+2] = np.sin(th); row[4*i] = -mu
            Ub.append(row); bu.append(0.)
        for s in (1, -1):
            row = np.zeros(nv); row[4*i+3] = s; row[4*i] = -c['mu_t']
            Ub.append(row); bu.append(0.)
        if c.get('A') is not None:
            A = np.asarray(c['A'], float); T = np.asarray(c['T'], float)
            M = np.column_stack([A @ n, A @ t1, A @ t2])
            for j in range(A.shape[0]):
                for s in (1, -1):
                    row = np.zeros(nv); row[4*i:4*i+3] = s*M[j]
                    Ub.append(row); bu.append(T[j])
        if c.get('perp') is not None:      # out-of-plane force of a 2-joint digit: structural only
            pv = np.asarray(c['perp'], float)
            pn = pv @ n, pv @ t1, pv @ t2
            cap = c.get('perp_cap', 0.0)
            row = np.zeros(nv); row[4*i:4*i+3] = pn
            Ub.append(row.copy()); bu.append(cap)
            Ub.append(-row); bu.append(cap)
        if c.get('Nmax') is not None:
            row = np.zeros(nv); row[4*i] = 1.
            Ub.append(row); bu.append(c['Nmax'])
    return Wc, np.array(Ub).reshape(-1, nv), np.array(bu), N, nv

def max_scale(contacts, p_ref, target, K=16, only_normal=False):
    """Max s >= 0 such that sum(contact wrenches) = s*target (target: 6-vector). Returns (s, forces)."""
    Wc, Ub, bu, N, nv = build(contacts, p_ref, K)
    if only_normal:  # zero tangential and torsion
        extra = []
        for i in range(N):
            for k in (1, 2, 3):
                row = np.zeros(nv); row[4*i+k] = 1.; extra.append((row, 0.)); extra.append((-row, 0.))
        Ub = np.vstack([Ub] + [e[0] for e in extra]); bu = np.concatenate([bu] + [np.zeros(len(extra))])
    Aeq = np.column_stack([Wc, -np.asarray(target, float)])
    Ub = np.column_stack([Ub, np.zeros(Ub.shape[0])])
    bounds = [(0, None) if k % 4 == 0 else (None, None) for k in range(nv)] + [(0, None)]
    c = np.zeros(nv+1); c[-1] = -1.
    res = linprog(c, A_ub=Ub, b_ub=bu, A_eq=Aeq, b_eq=np.zeros(6), bounds=bounds, method='highs')
    global last_status
    last_status = int(res.status)  # 0 optimal, 2 infeasible, 3 unbounded; callers may check
    if res.status != 0:
        return 0.0, None
    return float(res.x[-1]), res.x[:-1]

def gravity_target(mass, com, p_ref, gvec):
    F = mass*np.asarray(gvec, float)
    return -np.concatenate([F, np.cross(com - p_ref, F)])   # wrench that the hand must supply (sign: contacts cancel gravity)

def max_normal_each(contacts, p_ref, K=16):
    """Per-contact max normal force (tangential and torsion zero), joint-limit polytope respected."""
    out = []
    for i in range(len(contacts)):
        Wc, Ub, bu, N, nv = build([contacts[i]], p_ref, K)
        bounds = [(0, None), (0, 0), (0, 0), (0, 0)]
        c = np.zeros(4); c[0] = -1.
        res = linprog(c, A_ub=Ub, b_ub=bu, bounds=bounds, method='highs')
        out.append(float(-res.fun) if res.status == 0 else 0.0)
    return out
