"""Stepped-closure grasp check and wrench analysis for a fixed hand pose (evaluator-side, simulation only).

Pipeline for one candidate grasp (hand pose h in world, open joints qo, closed joints qc):
  1. teleport the hand to a pre-pose 'approach_m' behind h with open joints, then interpolate to h
     (no contact expected);
  2. close by interpolating joint targets qo -> qc with the real PD actuators (regrasp_bench._segment);
  3. hold the closed pose;
  4. evaluator flags: rack / palm / floor contact at any checked step (regrasp_bench.Trace);
  5. HandAudit: the settled contacts on the part must be opposed (thumb plus index or middle) and
     must come from right-hand links only;
  6. wrench LP (trimstack.wrench_lp) on the settled contacts with dist <= 0, per-digit joint limits,
     gravity rotated into the part frame. Load multiples: level carry (as held), turn sweep, sphere.

Units: metres, radians. Friction 'sim' = MuJoCo max(pad 1.7, part 0.65), torsion 0.015 m;
'spec' = part only 0.65 / 0.002 m.
"""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

from trimstack import regrasp_bench as rb
from trimstack.grasp_bench import NAMES
from trimstack.hand_audit import _FINGERS, _THUMB
from trimstack.wrench_lp import LPError, gravity_target, max_scale

G = 9.81
DIG = {"thumb": NAMES[0:3], "index": NAMES[3:5], "middle": NAMES[5:7]}
HAND_GROUP = {2: "thumb", 3: "index", 4: "middle"}
FRICTION = {"sim": (1.7, 0.015), "spec": (0.65, 0.002)}


def torque_limits(F):
    """Joint torque limits from the model actuators (not a hand-typed table)."""
    return {j: float(F.m.jnt_actfrcrange[F.m.joint(j).id, 1]) for j in NAMES}


def closed_pose(qo):
    qc = qo.copy()
    qc[1:3] -= 0.22
    qc[3:5] += 0.25
    qc[5:7] += 0.25
    return qc


def step_grasp(F, h, qo, qc=None, approach_m=0.08, n_app=1150, n_close=520, n_hold=220):
    """Stepped approach, closure and hold from the open pose. Returns (trace, qc)."""
    if qc is None:
        qc = np.clip(closed_pose(qo), F.limits[:, 0], F.limits[:, 1])
    pre = h.copy()
    pre[0] -= approach_m
    tr = rb.Trace(F)
    F.d.qpos[:7] = pre
    F.d.qpos[F.qi] = qo
    mj.mj_forward(F.m, F.d)
    tr.begin("approach")
    rb._segment(F, tr, n_app, pre, h, qo, qo)
    tr.begin("grasp")
    rb._segment(F, tr, n_close, h, h, qo, qc, grip=True)
    rb._segment(F, tr, n_hold, h, h, qc, qc, grip=True)
    tr.flush()
    return tr, qc


def settled_contacts(F):
    """Hand contacts with dist <= 0. Returns (i, hand_geom, kind), kind in {'digit','palm','rack'}.

    Trim-to-rack or trim-to-floor pairs are the part's own support and are ignored. A contact
    between a right-hand digit and the trim is 'digit'. The palm touching the trim is 'palm'.
    Any hand link touching the rack or floor is 'rack'. Hand-hand self contacts are ignored.
    """
    ct = F.d.contact
    out = []
    for i in range(ct.dist.shape[0]):
        if ct.dist[i] > 0:
            continue
        g1, g2 = (int(x) for x in ct.geom[i])
        gr1, gr2 = int(F.groups[g1]), int(F.groups[g2])
        if gr1 == 5 or gr2 == 5:
            other, gro = (g2, gr2) if gr1 == 5 else (g1, gr1)
            if gro in (2, 3, 4):
                out.append((i, other, 'digit'))
            elif gro == 1:
                out.append((i, other, 'palm'))
            # gro == 0 (rack/floor support): ignored
        elif {gr1, gr2} & {1, 2, 3, 4} and 0 in (gr1, gr2):
            hg = g1 if gr1 in (1, 2, 3, 4) else g2
            out.append((i, hg, 'rack'))
    return out


def audit(F, contacts):
    """HandAudit-style acceptance. Opposed = thumb plus index or middle (HandAudit._THUMB/_FINGERS).
    Clean = no palm or rack contact in the settled set."""
    names = set()
    bad = []
    for i, hg, kind in contacts:
        nm = F.m.body(F.m.geom_bodyid[hg]).name
        if kind != 'digit':
            bad.append((kind, nm))
        else:
            names.add(nm)
    opposed = (not _THUMB.isdisjoint(names)) and (not _FINGERS.isdisjoint(names))
    return dict(opposed=bool(opposed), clean=not bad, bad=bad, digit_links=sorted(names))


def wrench_from_contacts(F, contacts, mu_pair):
    """Contacts in the part frame for the LP. Returns list of dicts and the rotation R_wp."""
    Tp = F.part_T()
    Rpw = Tp[:3, :3]
    Tinv = np.linalg.inv(Tp)
    lim = torque_limits(F)
    cts = []
    mu, mut = mu_pair
    for i, hg, kind in contacts:
        if kind != 'digit':
            continue
        g1, g2 = (int(x) for x in F.d.contact.geom[i])
        part_is_2 = F.groups[g2] == 5
        p_w = F.d.contact.pos[i]
        n_w = F.d.contact.frame[i][:3] * (1 if part_is_2 else -1)
        dig = HAND_GROUP[int(F.groups[hg])]
        Jp = np.zeros((3, F.m.nv)); Jr = np.zeros((3, F.m.nv))
        mj.mj_jac(F.m, F.d, Jp, Jr, p_w, F.m.geom_bodyid[hg])
        cols = [F.m.joint(j).dofadr[0] for j in DIG[dig]]
        A = Jp[:, cols].T @ Rpw
        cts.append(dict(p=Tinv[:3, :3] @ p_w + Tinv[:3, 3], n=Tinv[:3, :3] @ n_w,
                        mu=mu, mu_t=mut, A=A, T=np.array([lim[j] for j in DIG[dig]]), digit=dig))
    return cts, Rpw


def load_multiples(F, cts, p_ref=None):
    """Load multiples along level carry (as held), a pitch sweep about world Y, and a sphere of
    directions. Returns dict with src, turn_min, sph_min, and status codes (raises on LP error)."""
    if not cts:
        return None
    part = F.meta
    m = part["mass_kg"]
    com = np.array(part["com_m"])
    if p_ref is None:
        p_ref = np.mean([c["p"] for c in cts], axis=0)
    Rpw = F.part_T()[:3, :3]
    gw = np.array([0.0, 0.0, -G])

    def lam(g_part):
        s, _, _ = max_scale(cts, p_ref, gravity_target(m, com, p_ref, g_part))
        return s

    # Level carry as held: part-frame gravity is Rpw.T @ g_world.
    src = lam(Rpw.T @ gw)
    turn = []
    for th in np.linspace(-np.pi / 2, np.pi / 2, 37):
        Ry = Rot.from_rotvec([0, th, 0]).as_matrix()
        turn.append(lam((Ry @ Rpw).T @ gw))
    k = np.arange(300) + 0.5
    phi = np.arccos(1 - 2 * k / 300)
    th2 = np.pi * (1 + 5 ** 0.5) * k
    sph = np.column_stack([np.cos(th2) * np.sin(phi), np.sin(th2) * np.sin(phi), np.cos(phi)]) * G
    sl = [lam(g) for g in sph]  # sphere directions are in the part frame
    return dict(src=round(float(src), 4), turn_min=round(float(min(turn)), 4),
                sph_min=round(float(min(sl)), 4), sph_frac_pos=round(float(np.mean(np.array(sl) > 0)), 3))


def min_clearance(F, hand_geoms, part_geoms=None, rack_geoms=None, cap=0.05):
    """Exact minimum distance (no margin) between the open hand and the part / rack."""
    def dmin(A, B):
        best = cap
        for a in A:
            for b in B:
                dd = mj.mj_geomDistance(F.m, F.d, a, b, cap, None)
                if dd < best:
                    best = dd
        return float(best)
    return dict(part=dmin(hand_geoms, part_geoms) if part_geoms is not None else None,
                rack=dmin(hand_geoms, rack_geoms) if rack_geoms is not None else None)


def clearance_from_collision(F, d_part=0.005, d_rack=0.010):
    """Open-hand clearance from the same collision engine as the physics (MuJoCo contacts), not
    mj_geomDistance: the latter uses convex hulls of the decomposed trim mesh and reports false
    penetrations. Temporarily sets margins to 10 mm, reads contacts with dist < margin, restores.
    Returns dict(part_mm, rack_mm, ok) where part_mm/rack_mm are the minimum MuJoCo distances found
    (capped at the margin) and ok means no hand-part contact < d_part and no hand-rack contact < d_rack.
    """
    m = F.m
    saved = m.geom_margin.copy()
    try:
        m.geom_margin[:] = 0.0
        m.geom_margin[(F.groups >= 1) & (F.groups <= 5)] = max(d_part, d_rack)
        m.geom_margin[F.groups == 0] = max(d_part, d_rack)
        mj.mj_fwdPosition(m, F.d)
        ct = F.d.contact
        best_part, best_rack = max(d_part, d_rack), max(d_part, d_rack)
        for i in range(ct.dist.shape[0]):
            g1, g2 = (int(x) for x in ct.geom[i])
            gr1, gr2 = int(F.groups[g1]), int(F.groups[g2])
            if gr1 == 5 or gr2 == 5:
                other = g2 if gr1 == 5 else g1
                if int(F.groups[other]) in (1, 2, 3, 4):
                    best_part = min(best_part, float(ct.dist[i]))
            elif {gr1, gr2} & {1, 2, 3, 4} and 0 in (gr1, gr2):
                rk = g2 if gr1 in (1, 2, 3, 4) else g1
                if rk == F.floor_id:
                    continue
                best_rack = min(best_rack, float(ct.dist[i]))
        ok = best_part >= d_part and best_rack >= d_rack
        return dict(part_mm=round(1000 * best_part, 2), rack_mm=round(1000 * best_rack, 2), ok=bool(ok))
    finally:
        m.geom_margin[:] = saved
        mj.mj_fwdPosition(m, F.d)


def hand_geom_ids(F):
    hand = np.where((F.groups >= 1) & (F.groups <= 4) & (F.m.geom_contype > 0))[0]
    part = np.where((F.groups == 5) & (F.m.geom_contype > 0))[0]
    rack = np.where((F.groups == 0) & (F.m.geom_contype > 0))[0]
    return hand, part, rack
