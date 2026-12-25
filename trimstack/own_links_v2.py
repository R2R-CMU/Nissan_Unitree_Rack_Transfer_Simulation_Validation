"""Own-link check for everybody: does the moving right arm (or the held part) come too close to the robot itself? Collision shapes AND visible meshes of every link, the smaller distance counts. Stand-alone: needs only numpy and mujoco. How to install and test it: OWN_LINK_HOWTO_v2.txt.
Version 2 (after review): the part is only left out against the hand that GRIPS it (version 1 with both arms in moving accepted a part inside the left hand); wrong input stops with an error; the upper arm (shoulder_yaw link) is looked at.
use:  from own_links_v2 import OwnLinks
      S = OwnLinks(model, part='part_S13')            no default: name the held part, None if nothing is held. moving=(...) prefixes of the links that count as moving, default right elbow, wrist, hand. grip='right': the hand that holds the part.
                                              held=False: the part is not in the hand (for example standing in the slot after the release); then it is checked against the gripping hand as well
      mujoco.mj_kinematics(model, data)               (or mj_forward)
      mm, a, b, kind = S.nearest(data)                smallest distance in mm (negative = inside), the two links, 'shape' or 'surface' of the second one
      S.too_close(data, limit=5.)                     dict 'a / b' -> mm for all pairs below the limit; empty = no pair below the limit
RULE: BOTH calls must be empty: too_close(data) and, for a held part, too_close(data, 10., only='part')."""
import numpy as np, mujoco as mj
MOVING = ('right_elbow', 'right_wrist', 'right_hand')
class OwnLinks:
    def __init__(self, m, part, moving=MOVING, root='pelvis', reach=.5, grip='right', held=True):
        self.held = bool(part) and held; self.m, self.reach, r = m, reach, m.body(root).id; M = mj.mjtGeom.mjGEOM_MESH; rob = [False] * m.nbody
        for i in range(1, m.nbody): rob[i] = i == r or rob[int(m.body_parentid[i])]
        nm = self.name = [m.body(int(x)).name for x in m.geom_bodyid]; bd = [int(x) for x in m.geom_bodyid]; col = lambda g: bool(m.geom_contype[g] | m.geom_conaffinity[g]); R = [g for g in range(m.ngeom) if rob[bd[g]] and (col(g) or m.geom_type[g] == M)]
        hull = {(bd[g], int(m.geom_dataid[g])) for g in R if col(g) and m.geom_type[g] == M}; R = [g for g in R if col(g) or (bd[g], int(m.geom_dataid[g])) not in hull]; self.kind = {g: 'shape' if col(g) else 'surface' for g in R}        # a visible mesh that is also the collision mesh counts once
        P = [g for g in range(m.ngeom) if part and nm[g] == part and col(g)]; assert not part or P, 'no part %s with collision shapes in the model' % part; self.part = part
        def joint_body(b):
            while b not in (0, r) and not m.body_jntnum[b]: b = int(m.body_parentid[b])
            return b
        up = lambda b: joint_body(int(m.body_parentid[b])) if b not in (0, r) else 0; J = {b: joint_body(b) for b in {bd[g] for g in R}}
        def apart(a, b):
            """Number of joints between two links if one hangs on the other, else 99."""
            for x, y in ((J[a], J[b]), (J[b], J[a])):
                n = 0
                while True:
                    if x == y: return n
                    if x in (0, r): break
                    x = up(x); n += 1
            return 99
        empty = [x for x in moving if not any(n.startswith(x) for n in nm)]; assert moving and not empty, 'no link of the model starts with %s' % empty; A = [g for g in R if nm[g].startswith(tuple(moving))]; sA = set(A); hand = lambda g: '_hand_' in nm[g] or nm[g].endswith('_wrist_yaw_link'); self.left_out = set()
        def ok(a, b):
            n = apart(bd[a], bd[b]); both = b in sA
            if n <= 1 or (both and n <= 2) or (hand(a) and hand(b) and nm[a][:5] == nm[b][:5]): self.left_out.add(' / '.join(sorted((nm[a], nm[b])))) if bd[a] != bd[b] else None; return False
            return True
        up_arm = [g for g in R if any(x.startswith(k) for x in moving for k in ('right_', 'left_') if nm[g] == k + 'shoulder_yaw_link')]        # upper arm of every moving arm: against all links that do not move and hang two or more joints away
        self.grip = [g for g in R if hand(g) and nm[g].startswith(grip)]; assert self.grip or not part, 'no hand link starts with %s' % grip; gs = set(self.grip) if self.held else set()
        self.pairs = [(a, b) for i, a in enumerate(A) for b in R if (b not in sA or b > a) and ok(a, b)] + [(a, b) for a in up_arm for b in R if b not in sA and b not in up_arm and apart(bd[a], bd[b]) >= 2] + [(p, b) for p in P for b in R if b not in gs]
    def _look(self, d):
        """Wrong input must not look like an allowed posture."""
        if not np.isfinite(d.geom_xpos).all() or not d.geom_xpos.any(): raise ValueError('positions are not finite or mj_kinematics was not called')
        if self.held and min(self._dist(d, a, b, .05) for a in range(self.m.ngeom) if self.name[a] == self.part and (self.m.geom_contype[a] | self.m.geom_conaffinity[a]) for b in self.grip) >= .05: raise ValueError('%s is 50 mm or more away from the gripping hand: wrong part? If it is not held, use held=False' % self.part)
    def _dist(self, d, a, b, far):
        m = self.m
        if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] >= far: return far
        return mj.mj_geomDistance(m, d, a, b, far, self._f)
    _f = np.zeros(6)
    def nearest(self, d, only=None):
        self._look(d); best = (self.reach, None)
        for a, b in self.pairs:
            if only == 'part' and self.name[a] != self.part: continue
            v = self._dist(d, a, b, best[0])
            if v < best[0]: best = (v, (a, b))
        return (1e3 * self.reach, None, None, None) if best[1] is None else (1e3 * best[0], self.name[best[1][0]], self.name[best[1][1]], self.kind[best[1][1]])
    def too_close(self, d, limit=5., only=None):
        self._look(d); o = {}
        for a, b in self.pairs:
            if only == 'part' and self.name[a] != self.part: continue
            v = 1e3 * self._dist(d, a, b, limit / 1e3)
            if v < limit: k = self.name[a] + ' / ' + self.name[b]; o[k] = round(min(v, o.get(k, limit)), 2)
        return o
if __name__ == '__main__':        # installation check: python own_links_v2.py path/to/g1_free.xml
    import sys, json; from pathlib import Path
    R = json.loads((Path(__file__).resolve().parent / 'own_links_reference_v2.json').read_text()); m = mj.MjModel.from_xml_path(sys.argv[1]); d = mj.MjData(m)
    for n, v in R['joints'].items(): d.qpos[m.joint(n).qposadr[0]] = v
    mj.mj_kinematics(m, d); S = OwnLinks(m, part=None); x = S.nearest(d); print('%.2f mm %s / %s (%s), %d pairs; expected %.2f mm %s / %s (%s), %d pairs' % (*x, len(S.pairs), R['nearest_mm'], *R['links'], R['pairs'])); assert abs(x[0] - R['nearest_mm']) < .05 and list(x[1:]) == R['links'] and len(S.pairs) == R['pairs']
    d.qpos[m.joint('right_elbow_joint').qposadr[0]] -= .10; mj.mj_kinematics(m, d); print('same posture, right_elbow_joint - 0.10 rad: %.2f mm %s / %s (%s)' % S.nearest(d), '| below 5 mm:', S.too_close(d)); assert abs(S.nearest(d)[0] + 4.74) < .05; print('INSTALLATION OK')
