"""Physics validation of Dex3 pinch grasps on the trim (standalone; no robot, rack or station).

A grasp is a target frame in the part's frame: origin = where the pinch should close, X = closing axis (thumb toward
the index/middle pads), Z = approach direction (palm toward the pinch). Our hand's pinch frame (pinch.py posture) is
placed on it. One trial:
  1. the part rests on a table in a stable pose (from the drop test);
  2. the open hand is placed 50 mm back along -Z; any hand-part or hand-table penetration there or at the grasp
     (open fingers, kinematic) rejects the grasp as `blocked`;
  3. the wrist moves in over 0.5 s (welded to a mocap target: an ideal arm), the fingers close under the pipeline's
     PD gains and torque limits toward the pinch target (contact posture + 0.3 rad) over 0.6 s, settle 0.3 s;
  4. lift 0.15 m in 1.0 s, hold 0.5 s, shake +-30 mm at 2 Hz along x, y, z (0.5 s each);
  5. success: the part is off the table, its pose relative to the wrist moved < 10 mm and < 8 deg from the end of
     closing, and every finger-part contact point lies within 2 mm of the scanned (visual) surface.
Usage as a library; see run_*.py."""
import os, json, numpy as np, mujoco
from hand import hand_xml, Hand
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
PINCH_Q = np.load(os.path.join(HERE, 'pinch_contact.npy'))     # thumb_0..middle_1 at pad contact
OVERSHOOT = np.array([0, .2, .2, .1, .1, .1, .1]) * np.sign(PINCH_Q)   # thumb supplies the squeeze; fingers near a position stop (kp*0.1 = 0.67 N m, unsaturated)
PRESHAPE_GAP = .030
SHAKE = .03                                  # m, 2 Hz: peak 4.7 m/s2                          # pad gap (m) the hand approaches with


def part_xml(folder, mass, friction=.7, pose=np.eye(4)):
    files = sorted(f for f in os.listdir(folder) if f.startswith('p') and f.endswith('.obj'))
    assets = ''.join(f'<mesh name="tp{i}" file="{os.path.abspath(os.path.join(folder, f))}"/>' for i, f in enumerate(files))
    q = Rot.from_matrix(pose[:3, :3]).as_quat(scalar_first=True)
    geoms = ''.join(f'<geom type="mesh" mesh="tp{i}" friction="{friction} .005 .0001" rgba=".1 .1 .1 1" '
                    f'contype="1" conaffinity="1" density="0" condim="4"/>' for i in range(len(files)))
    body = (f'<body name="part" pos="{" ".join(map(str, pose[:3, 3]))}" quat="{" ".join(map(str, q))}"><freejoint name="part_free"/>'
            f'{geoms}<inertial pos="CM" mass="{mass}" diaginertia="II"/></body>'
            '<geom name="table" type="box" size=".6 .6 .02" pos="0 0 -.02" friction=".7 .005 .0001" contype="1" conaffinity="1"/>')
    return body, assets


class Lab:
    def __init__(self, folder, mass=.3, pad_friction=1.2, part_friction=.7, table=True):
        self.table = table   # False: no support; the part is welded in place until the fingers have closed
        import trimesh
        vis = trimesh.load(os.path.join(folder, 'visual.stl'))
        self.vis = vis
        self.cm = vis.center_mass
        I = vis.moment_inertia * (mass / vis.volume)        # uniform shell density
        self.diag = np.linalg.eigvalsh(I)
        pts, _ = trimesh.sample.sample_surface_even(vis, 120000, seed=1)
        self.tree = cKDTree(pts)
        self.folder, self.mass, self.pf, self.partf = folder, mass, pad_friction, part_friction
        self.models = {}

    def build(self, rest):
        """rest: 4x4 part pose resting on the table (z=0 top)."""
        key = rest.tobytes()
        if key in self.models: return self.models[key]
        body, assets = part_xml(self.folder, self.mass, self.partf, rest)
        body = body.replace('pos="CM"', 'pos="%g %g %g"' % tuple(self.cm)).replace('diaginertia="II"', '')
        # full inertia about the centre of mass, in the part frame
        I = self.vis.moment_inertia * (self.mass / self.vis.volume)
        body = body.replace(f'mass="{self.mass}" ', f'mass="{self.mass}" fullinertia="{I[0,0]:g} {I[1,1]:g} {I[2,2]:g} {I[0,1]:g} {I[0,2]:g} {I[1,2]:g}" ')
        if not self.table:
            body = body.replace('pos="0 0 -.02"', 'pos="0 0 -5"')
        xml = hand_xml(part_xml=body, pad_friction=self.pf, extra_assets=assets)
        xml = xml.replace('</equality>', '<weld name="hold" body1="part" solref="-20000 -283"/></equality>')
        m = mujoco.MjModel.from_xml_string(xml)
        for g in range(m.ngeom):                              # finger links share the pad friction in this sweep
            if m.body(m.geom_bodyid[g]).name.startswith('right_hand_') and m.geom_contype[g]:
                m.geom_friction[g, 0] = self.pf
        self.models[key] = m
        return m


def pinch_frame(m, d, h, Q=None):
    """Our hand's pinch frame in the wrist frame, at the contact posture."""
    w = m.body('right_wrist_yaw_link').id
    d.qpos[h.q] = PINCH_Q if Q is None else Q; mujoco.mj_kinematics(m, d)
    R = d.xmat[w].reshape(3, 3); p = d.xpos[w]
    t = R.T @ (d.geom_xpos[m.geom('pad_thumb').id] - p)
    f = R.T @ ((d.geom_xpos[m.geom('pad_index').id] + d.geom_xpos[m.geom('pad_middle').id]) / 2 - p)
    o = (t + f) / 2; X = (f - t) / np.linalg.norm(f - t)
    palm = np.array([.0415, -.003, 0.])
    Z = o - palm; Z -= X * (Z @ X); Z /= np.linalg.norm(Z); Y = np.cross(Z, X)
    F = np.eye(4); F[:3, :3] = np.c_[X, Y, Z]; F[:3, 3] = o
    return F


def preshape(m, d, h, gap=None, Q=None):
    """Closure c (of PINCH_Q) at which the pad gap equals PRESHAPE_GAP; the path's gap shrinks monotonically."""
    gap = PRESHAPE_GAP if gap is None else gap
    lo, hi = 0., 1.
    for _ in range(30):
        c = (lo + hi) / 2; d.qpos[h.q] = c * (PINCH_Q if Q is None else Q); mujoco.mj_kinematics(m, d)
        t = d.geom_xpos[m.geom('pad_thumb').id]; f = (d.geom_xpos[m.geom('pad_index').id] + d.geom_xpos[m.geom('pad_middle').id]) / 2
        g = np.linalg.norm(t - f) - m.geom_size[m.geom('pad_thumb').id][0] - m.geom_size[m.geom('pad_index').id][0]
        lo, hi = (c, hi) if g > gap else (lo, c)
    return lo


def set_hand(m, d, W):
    q = Rot.from_matrix(W[:3, :3]).as_quat(scalar_first=True)
    j = m.joint('hand_free').qposadr[0]
    d.qpos[j:j + 3] = W[:3, 3]; d.qpos[j + 3:j + 7] = q
    d.mocap_pos[0] = W[:3, 3]; d.mocap_quat[0] = q
    d.qvel[m.joint('hand_free').dofadr[0]:m.joint('hand_free').dofadr[0] + 6] = 0


def hand_part_rel(m, d):
    w = m.body('right_wrist_yaw_link').id; b = m.body('part').id
    Rw = d.xmat[w].reshape(3, 3); Rb = d.xmat[b].reshape(3, 3)
    return Rw.T @ (d.xpos[b] - d.xpos[w]), Rw.T @ Rb


def penetration(m, d, tol=.001):
    """Deepest hand-vs-(part|table) penetration (m) for the current kinematic state."""
    mujoco.mj_forward(m, d)
    worst = [0., 0.]
    tb = m.geom('table').id; pb = m.body('part').id
    for c in d.contact[:d.ncon]:
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        names = (m.body(b1).name, m.body(b2).name)
        hand = any(n.startswith(('right_hand_', 'right_wrist', 'hand')) for n in names)
        if hand and pb in (b1, b2): worst[0] = max(worst[0], -c.dist)
        if hand and tb in (c.geom1, c.geom2): worst[1] = max(worst[1], -c.dist)
    return worst


POSTURES = {'pinch': lambda: (PINCH_Q, OVERSHOOT),
            # the pipeline's own closing: drive to physics.HAND_ANGLES (pads ~20 mm apart when nothing is held)
            'wrap': lambda: (__import__('hand').SHUT, np.zeros(7))}


def trial(lab, rest, grasp_obj, dpos=np.zeros(3), drot=np.zeros(3), posture='pinch', wrist=False, open_approach=False):
    """grasp_obj: 4x4 target pinch frame in the PART frame. dpos/drot: wrist pose error (world, m / rad)."""
    Q, OV = POSTURES[posture]()
    m = lab.build(rest); d = mujoco.MjData(m); h = Hand(m, d)
    F = pinch_frame(m, d, h, Q)
    cpre = 0. if open_approach else preshape(m, d, h, Q=Q)
    d.qpos[h.q] = cpre * Q
    pj = m.joint('part_free').qposadr[0]
    # settle the part on the table first (no hand nearby)
    far = np.eye(4); far[:3, 3] = [0, 0, 1.5]; set_hand(m, d, far)
    hold = m.equality('hold').id if not lab.table else None
    if hold is None:
        for _ in range(250): mujoco.mj_step(m, d)       # settle on the table
    else:
        mujoco.mj_forward(m, d)                          # held by the weld at its model (rest) pose
    d.qpos[h.q] = cpre * Q; d.qvel[h.v] = 0
    P = np.eye(4); P[:3, :3] = Rot.from_quat(d.qpos[pj + 3:pj + 7], scalar_first=True).as_matrix(); P[:3, 3] = d.qpos[pj:pj + 3]
    T = P @ grasp_obj
    W = T if wrist else T @ np.linalg.inv(F)       # wrist=True: grasp_obj is our wrist pose itself
    if wrist: T = W @ F                               # its pinch frame, for the approach direction
    E = np.eye(4); E[:3, :3] = Rot.from_rotvec(drot).as_matrix(); E[:3, 3] = dpos
    W = E @ W                                   # error applied in world about the wrist
    pre = W.copy(); pre[:3, 3] -= T[:3, 2] * .05
    # kinematic clearance of the open hand at pre-grasp and at the grasp
    saved = d.qpos.copy()
    for X in (pre, W):
        set_hand(m, d, X)
        pen = penetration(m, d)
        if pen[0] > .002: return dict(ok=False, why='blocked_part')
        if pen[1] > .002: return dict(ok=False, why='blocked_table')
    d.qpos[:] = saved; set_hand(m, d, pre); mujoco.mj_forward(m, d)
    steps = lambda s: int(round(s / m.opt.timestep))
    def run(n, fn):
        for k in range(n):
            fn(k / max(n - 1, 1)); mujoco.mj_step(m, d)
    q0 = Rot.from_matrix(pre[:3, :3]).as_quat(scalar_first=True)
    def move(u, A, B):
        d.mocap_pos[0] = A[:3, 3] + (B[:3, 3] - A[:3, 3]) * (3 * u * u - 2 * u ** 3)
    run(steps(.5), lambda u: (move(u, pre, W), h.drive(cpre, shut=Q)))
    approach_push = float(np.linalg.norm(d.xpos[m.body('part').id] - P[:3, 3]))
    target = np.clip(Q + OV, m.jnt_range[[m.joint('right_hand_' + f + '_joint').id for f in
                     ('thumb_0', 'thumb_1', 'thumb_2', 'index_0', 'index_1', 'middle_0', 'middle_1')], 0],
                     m.jnt_range[[m.joint('right_hand_' + f + '_joint').id for f in
                     ('thumb_0', 'thumb_1', 'thumb_2', 'index_0', 'index_1', 'middle_0', 'middle_1')], 1])
    run(steps(.6), lambda u: h.drive(1., shut=cpre * Q + (3 * u * u - 2 * u ** 3) * (target - cpre * Q)))
    run(steps(.3), lambda u: h.drive(1., shut=target))
    diag = dict(q_minus_contact=np.round(d.qpos[h.q] - Q, 2).tolist(),
                saturated=[bool(abs(d.ctrl[a]) >= l - 1e-6) for a, l in zip(h.a, h.lim)])
    pads = {m.geom('pad_' + n).id: n for n in ('thumb', 'index', 'middle')}; fz = {n: 0. for n in pads.values()}
    f6 = np.zeros(6)
    for i, c in enumerate(d.contact[:d.ncon]):
        for g in (c.geom1, c.geom2):
            if g in pads and m.body('part').id in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]):
                mujoco.mj_contactForce(m, d, i, f6); fz[pads[g]] += f6[0]
    diag['pad_normal_N'] = {k: round(v, 1) for k, v in fz.items()}
    by = {}
    for i, c in enumerate(d.contact[:d.ncon]):
        bs = (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])
        if m.body('part').id in bs:
            o = bs[1] if bs[0] == m.body('part').id else bs[0]; nm = m.body(o).name.replace('right_hand_', '')
            g = c.geom2 if bs[0] == m.body('part').id else c.geom1
            nm += '/pad' if g in pads else ''
            mujoco.mj_contactForce(m, d, i, f6); by[nm] = round(by.get(nm, 0) + float(f6[0]), 1)
    diag['by_body_N'] = by
    # contact fidelity: finger/pad contact points vs the scanned surface
    pb = m.body('part').id; off = []
    Rp = d.xmat[pb].reshape(3, 3); xp = d.xpos[pb].copy()          # the part's pose now (it may have been nudged)
    moved = float(np.linalg.norm(xp - P[:3, 3]))
    for c in d.contact[:d.ncon]:
        bs = (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])
        if pb in bs and any(m.body(b).name.startswith('right_hand_') or m.body(b).name == 'right_wrist_yaw_link' for b in bs):
            off.append(lab.tree.query(Rp.T @ (c.pos - xp))[0])
    if not off:
        return dict(ok=False, why='no_contact')
    if hold is not None:
        # release gently: soften the weld over 0.3 s so the part settles into the hand's own force balance
        # instead of springing out when an imbalanced squeeze (the arm can push) is suddenly unopposed
        base = m.eq_solref[hold].copy()
        run(steps(.3), lambda u: (m.eq_solref.__setitem__(hold, [base[0] / (1 + 200 * u * u), base[1] / np.sqrt(1 + 200 * u * u)]), h.drive(1., shut=target)))
        d.eq_active[hold] = 0; m.eq_solref[hold] = base
    settle_shift = float(np.linalg.norm(d.xpos[m.body('part').id] - xp))
    run(steps(.2), lambda u: h.drive(1., shut=target))
    if getattr(lab, 'verbose', False):
        pen = max([-c.dist for c in d.contact[:d.ncon]] + [0.]); efrc = 0.
        if hold is not None:
            efrc = float(np.linalg.norm(d.efc_force[d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY][:3])) if d.nefc else 0.
        diag['release'] = dict(max_pen_mm=round(pen * 1000, 2), weld_force_N=round(efrc, 1))
        trace = []
        for k in range(25):
            h.drive(1., shut=target); mujoco.mj_step(m, d)
            if k % 5 == 4: trace.append(round(float(np.linalg.norm(d.cvel[m.body('part').id][3:])), 3))
        diag['release']['part_speed'] = trace
    p0, R0 = hand_part_rel(m, d)
    def moved_in_hand():
        p1, R1 = hand_part_rel(m, d)
        return float(np.linalg.norm(p1 - p0)), float(np.degrees(Rot.from_matrix(R0.T @ R1).magnitude()))
    stages = {}
    run(steps(.5), lambda u: h.drive(1., shut=target)); stages['hold'] = moved_in_hand()
    top = W.copy(); top[:3, 3] += [0, 0, .15]
    run(steps(1.), lambda u: (move(u, W, top), h.drive(1., shut=target)))
    run(steps(.5), lambda u: h.drive(1., shut=target)); stages['lift'] = moved_in_hand()
    for ax in range(3):
        def shake(u, ax=ax):
            d.mocap_pos[0] = top[:3, 3] + np.eye(3)[ax] * SHAKE * np.sin(2 * np.pi * 2 * u * .5)
            h.drive(1., shut=target)
        run(steps(.5), shake)
    stages['shake'] = moved_in_hand()
    slip, turn = stages['shake']
    failed_at = next((k for k, (a, b) in stages.items() if a >= .010 or b >= 8), None)
    lifted = d.qpos[pj + 2] > P[2, 3] + .08
    ok = bool(lifted and slip < .010 and turn < 8 and max(off) < .002)
    why = 'ok' if ok else ('dropped' if not lifted else 'off_surface' if max(off) >= .002 else 'slipped')
    return dict(ok=ok, why=why, slip_mm=round(slip * 1000, 1), turn_deg=round(turn, 1), pushed_mm=round(moved * 1000, 1), approach_push_mm=round(approach_push * 1000, 1),
                contact_off_mm=round(max(off) * 1000, 2), contacts=len(off), failed_at=failed_at, settle_mm=round(settle_shift * 1000, 1), **(diag if getattr(lab, 'verbose', False) else {}))
