"""Physics validation of Dex3 grasps on the trim (standalone; no robot, rack or station). v3 (after review, 12-09).

A grasp is a 4x4 frame in the part's frame: origin = grasp point, X = closing axis (thumb toward the index/middle
pads), Z = approach. For posture 'pinch' our hand's pad-contact frame is placed on it; for 'wrap' (the pipeline's own
closed posture, physics.HAND_ANGLES) the pipeline's grasp_center site is. wrist=True: the frame is our wrist pose.
One trial:
  1. table=True: the part settles on a table in a stable pose; table=False: a weld holds the part in place until the
     fingers have closed (grasp quality without support clearance);
  2. the hand (preshaped to a 30 mm pad gap, or open) is placed 50 mm back along the approach (-Z of the grasp frame;
     for wrist=True the wrist palm normal, GraspGen-X's approach); any hand-part / hand-table
     penetration > 2 mm there or at the grasp rejects it (blocked_part / blocked_table: relative to the colliders);
  3. approach 0.5 s (wrist welded to a mocap target: a stiff arm), close under the pipeline's PD gains and torque
     limits 0.6 s, settle 0.3 s; the support (weld) is softened and released over 0.3 s;
  4. hold 0.5 s, lift 0.15 m in 1 s, hold 0.5 s, shake +-30 mm along x, y, z (0.5 s each, zero start/end velocity);
  5. `secure`: lifted, and from after the release settle the grasp point moves < 10 mm and the part turns < 8 deg in
     the hand at any sampled time (running maximum through lift and shake). `ok`/precise: the GRASP POINT moved < 10 mm in the wrist frame and the part turned < 8 deg, both counted from
     the end of closing (so the release settle counts); finger contacts within 2 mm of the scanned surface (exact
     point-to-mesh distance) after closing and after the lift.
Pose error (dpos, drot) is applied about the grasp point, in world axes."""
import os, json, numpy as np, mujoco
from hand import hand_xml, Hand
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot
HERE = os.path.dirname(os.path.abspath(__file__))
PINCH_Q = np.load(os.path.join(HERE, 'pinch_contact.npy'))     # thumb_0..middle_1 at pad contact
OVERSHOOT = np.array([0, .2, .2, .1, .1, .1, .1]) * np.sign(PINCH_Q)   # thumb supplies the squeeze; fingers near a position stop (kp*0.1 = 0.67 N m, unsaturated)
PRESHAPE_GAP = .030                          # pad gap (m) the hand approaches with
SHAKE = .03                                  # m amplitude, one 0.5 s cycle per axis, zero velocity at both ends


def part_xml(folder, mass, friction=.7, pose=np.eye(4)):
    files = sorted(f for f in os.listdir(folder) if f.startswith('p') and f.endswith('.obj'))
    assets = ''.join(f'<mesh name="tp{i}" file="{os.path.abspath(os.path.join(folder, f))}"/>' for i, f in enumerate(files))
    q = Rot.from_matrix(pose[:3, :3]).as_quat(scalar_first=True)
    geoms = ''.join(f'<geom type="mesh" mesh="tp{i}" friction="{friction} .005 .0001" rgba=".1 .1 .1 1" '
                    f'contype="2" conaffinity="11" density="0" condim="4"/>' for i in range(len(files)))
    body = (f'<body name="part" pos="{" ".join(map(str, pose[:3, 3]))}" quat="{" ".join(map(str, q))}"><freejoint name="part_free"/>'
            f'{geoms}<inertial pos="CM" mass="{mass}" diaginertia="II"/></body>'
            '<geom name="table" type="box" size=".6 .6 .02" pos="0 0 -.02" friction=".7 .005 .0001" contype="2" conaffinity="11"/>')
    return body, assets


class Lab:
    def __init__(self, folder, mass=.3, pad_friction=1.0, part_friction=.7, table=True, link_friction=.5):
        self.table = table   # False: no support; the part is welded in place until the fingers have closed
        import trimesh
        vis = trimesh.load(os.path.join(folder, 'visual.stl'))
        self.vis = vis
        self.cm = vis.center_mass
        I = vis.moment_inertia * (mass / vis.volume)        # uniform shell density
        self.diag = np.linalg.eigvalsh(I)
        self.folder, self.mass, self.pf, self.partf, self.lf = folder, mass, pad_friction, part_friction, link_friction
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
        xml = hand_xml(part_xml=body, pad_friction=self.pf, extra_assets=assets, link_friction=self.lf)
        active = 'false' if self.table else 'true'
        xml = xml.replace('</equality>', f'<weld name="hold" body1="part" solref="-20000 -283" active="{active}"/></equality>')
        m = mujoco.MjModel.from_xml_string(xml)
        self.models[key] = m
        return m


def pinch_frame(m, d, h, Q=None, site=False):
    """Our hand's grasp frame in the wrist frame at posture Q: origin = pad midpoint (or the grasp_center site),
    X = thumb pad -> index/middle pad midpoint, Z = from the palm toward the origin, orthogonalised."""
    w = m.body('right_wrist_yaw_link').id
    d.qpos[h.q] = PINCH_Q if Q is None else Q; mujoco.mj_kinematics(m, d)
    R = d.xmat[w].reshape(3, 3); p = d.xpos[w]
    t = R.T @ (d.geom_xpos[m.geom('pad_thumb').id] - p)
    f = R.T @ ((d.geom_xpos[m.geom('pad_index').id] + d.geom_xpos[m.geom('pad_middle').id]) / 2 - p)
    o = (t + f) / 2 if not site else R.T @ (d.site_xpos[m.site('grasp_center').id] - p)
    X = (f - t) / np.linalg.norm(f - t)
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


def hand_part_rel(m, d, g):
    """Grasp point g (part frame) and the part's rotation, both in the wrist frame."""
    w = m.body('right_wrist_yaw_link').id; b = m.body('part').id
    Rw = d.xmat[w].reshape(3, 3); Rb = d.xmat[b].reshape(3, 3)
    return Rw.T @ (Rb @ g + d.xpos[b] - d.xpos[w]), Rw.T @ Rb


def off_surface(lab, m, d):
    """Exact distances (m) from each finger-part contact point to the scanned surface."""
    pb = m.body('part').id; Rp = d.xmat[pb].reshape(3, 3); xp = d.xpos[pb]; pts = []
    for c in d.contact[:d.ncon]:
        bs = (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])
        if pb in bs and any(m.body(b).name.startswith('right_hand_') or m.body(b).name == 'right_wrist_yaw_link' for b in bs):
            pts.append(Rp.T @ (c.pos - xp))
    if not pts: return []
    return list(lab.vis.nearest.on_surface(np.array(pts))[1])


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
SITE = {'pinch': False, 'wrap': True}


def trial(lab, rest, grasp_obj, dpos=np.zeros(3), drot=np.zeros(3), posture='pinch', wrist=False, open_approach=False, preshape_gap=None):
    """grasp_obj: 4x4 target pinch frame in the PART frame. dpos/drot: wrist pose error (world, m / rad)."""
    Q, OV = POSTURES[posture]()
    m = lab.build(rest); d = mujoco.MjData(m); h = Hand(m, d)
    F = pinch_frame(m, d, h, Q, site=SITE[posture])
    cpre = 0. if open_approach else preshape(m, d, h, gap=preshape_gap, Q=Q)
    d.qpos[h.q] = cpre * Q
    pj = m.joint('part_free').qposadr[0]
    # settle the part on the table first (no hand nearby)
    far = np.eye(4); far[:3, 3] = [0, 0, 1.5]; set_hand(m, d, far)
    hold = None if lab.table else m.equality('hold').id
    if lab.table:
        for _ in range(250): mujoco.mj_step(m, d)       # settle on the table
    else:
        mujoco.mj_forward(m, d)                          # held by the weld at its model (rest) pose
    d.qpos[h.q] = cpre * Q; d.qvel[h.v] = 0
    P = np.eye(4); P[:3, :3] = Rot.from_quat(d.qpos[pj + 3:pj + 7], scalar_first=True).as_matrix(); P[:3, 3] = d.qpos[pj:pj + 3]
    T = P @ grasp_obj
    W = T if wrist else T @ np.linalg.inv(F)       # wrist=True: grasp_obj is our wrist pose itself
    if wrist: T = W @ F                               # its pinch frame: the grasp point
    E = np.eye(4); E[:3, :3] = Rot.from_rotvec(drot).as_matrix()
    E[:3, 3] = T[:3, 3] + dpos - E[:3, :3] @ T[:3, 3]      # rotate about the grasp point, then shift (world axes)
    W = E @ W
    gp = (np.linalg.inv(P) @ np.r_[T[:3, 3], 1.])[:3]   # the grasp point in the part frame
    approach = W[:3, 1] if wrist else T[:3, 2]          # wrist=True (GraspGen-X palm-aligned): its approach = our palm normal
    pre = W.copy(); pre[:3, 3] -= approach * .05
    # kinematic clearance of the open hand at pre-grasp and at the grasp
    saved = d.qpos.copy()
    for X in (pre, W):
        set_hand(m, d, X)
        pen = penetration(m, d)
        if pen[0] > .002: return dict(ok=False, why='blocked_part')
        if pen[1] > .002: return dict(ok=False, why='blocked_table')
    d.qpos[:] = saved; set_hand(m, d, pre); mujoco.mj_forward(m, d)
    steps = lambda s: int(round(s / m.opt.timestep))
    track = {'on': False, 'max': [0., 0.]}           # running max of in-hand motion since the release settle
    def run(n, fn):
        for k in range(n):
            fn(k / max(n - 1, 1)); mujoco.mj_step(m, d)
            if track['on'] and k % 5 == 0:
                a, b = since_release(); track['max'] = [max(track['max'][0], a), max(track['max'][1], b)]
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
    # contact fidelity right after closing
    pb = m.body('part').id; xp = d.xpos[pb].copy()
    moved = float(np.linalg.norm(xp - P[:3, 3]))
    off = off_surface(lab, m, d)
    if not off:
        return dict(ok=False, why='no_contact')
    p0, R0 = hand_part_rel(m, d, gp)                   # reference: end of closing, before any release
    def moved_in_hand():
        p1, R1 = hand_part_rel(m, d, gp)
        return float(np.linalg.norm(p1 - p0)), float(np.degrees(Rot.from_matrix(R0.T @ R1).magnitude()))
    stages = {}
    if hold is not None:
        base = m.eq_solref[hold].copy()
        run(steps(.3), lambda u: (m.eq_solref.__setitem__(hold, [base[0] / (1 + 200 * u * u), base[1] / np.sqrt(1 + 200 * u * u)]), h.drive(1., shut=target)))
        d.eq_active[hold] = 0; m.eq_solref[hold] = base
    run(steps(.5), lambda u: h.drive(1., shut=target)); stages['release'] = moved_in_hand()
    p_rel, R_rel = hand_part_rel(m, d, gp)            # second reference: after the release settle (secure-hold test)
    track['on'] = True
    def since_release():
        p1, R1 = hand_part_rel(m, d, gp)
        return float(np.linalg.norm(p1 - p_rel)), float(np.degrees(Rot.from_matrix(R_rel.T @ R1).magnitude()))
    top = W.copy(); top[:3, 3] += [0, 0, .15]
    run(steps(1.), lambda u: (move(u, W, top), h.drive(1., shut=target)))
    run(steps(.5), lambda u: h.drive(1., shut=target)); stages['lift'] = moved_in_hand()
    off2 = off_surface(lab, m, d)
    for ax in range(3):
        def shake(u, ax=ax):
            d.mocap_pos[0] = top[:3, 3] + np.eye(3)[ax] * SHAKE / .770 * np.sin(2 * np.pi * u) * np.sin(np.pi * u)
            h.drive(1., shut=target)
        run(steps(.5), shake)
    stages['shake'] = moved_in_hand()
    post = since_release(); post = (max(post[0], track['max'][0]), max(post[1], track['max'][1]))
    sides = {'thumb': 0., 'fingers': 0., 'palm': 0.}; f6 = np.zeros(6)
    for i, c in enumerate(d.contact[:d.ncon]):
        bs = (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])
        if m.body('part').id not in bs: continue
        o = m.body(bs[1] if bs[0] == m.body('part').id else bs[0]).name
        k = 'thumb' if 'thumb' in o else 'fingers' if ('index' in o or 'middle' in o) else 'palm' if o.startswith(('right_wrist', 'hand')) else None
        if k: mujoco.mj_contactForce(m, d, i, f6); sides[k] += float(f6[0])
    slip, turn = max(a for a, _ in stages.values()), max(b for _, b in stages.values())
    failed_at = next((k for k, (a, b) in stages.items() if a >= .010 or b >= 8), None)
    lifted = d.qpos[pj + 2] > P[2, 3] + .08
    worst = max(off + off2)
    ok = bool(lifted and slip < .010 and turn < 8 and worst < .002)
    why = 'ok' if ok else ('dropped' if not lifted else 'off_surface' if worst >= .002 else 'slipped')
    secure = bool(lifted and post[0] < .010 and post[1] < 8 and worst < .002)
    return dict(ok=ok, why=why, secure=secure, settle_mm=round(stages['release'][0] * 1000, 1), settle_deg=round(stages['release'][1], 1),
                post_slip_mm=round(post[0] * 1000, 1), post_turn_deg=round(post[1], 1), end_force_N={k: round(v, 1) for k, v in sides.items()}, slip_mm=round(slip * 1000, 1), turn_deg=round(turn, 1), pushed_mm=round(moved * 1000, 1),
                approach_push_mm=round(approach_push * 1000, 1), contact_off_mm=round(worst * 1000, 2), contacts=len(off),
                failed_at=failed_at, **(diag if getattr(lab, 'verbose', False) else {}))
