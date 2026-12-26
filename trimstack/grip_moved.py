"""Rule A of DECISION_grip_watch_v3.txt (7e0c09f4): how far the part moved in the hand between two own hand pictures, against its distance to the hand. ONLY PRINTED. Switch TRIM_RUN_B_GRIP_MOVED: unset (off), print, or refuse.
moved  way of the farthest corner of the part (its convex hull, in the wrist frame) from the late picture before stage 1 to the picture before leg 1
limit  smallest distance of the part to the links of the hand that do not hold it, in the first of the two poses with the finger joints of that moment, less the distance of the rule hand_links (part to hand) of the planner
The pairs inside the hand, which the planner's own check counts too, are left out here: they would give 9.53 instead of 12.67 mm in f2 (SPEC_grip_watch_v3.txt 874e99ce, A1).
What it is not: the limit has no derivation as a sign of a weak grip, and it could refuse good grips (f1, perhaps m1). It is not tested on grips that nobody had seen. Until that is done nobody says that the program notices a weak grip. It holds for simulation runs only.
print: nothing of it may end, delay or change a run. The number is calculated after the log of the run is written, from two poses that the driver kept; a missing value is printed as 'not measured' with its reason."""
import numpy as np
from scipy.spatial import ConvexHull

SWITCH = 'TRIM_RUN_B_GRIP_MOVED'


def moved_rule(env):
    """'' (off), 'print' or 'refuse'. Raises ValueError by name for another value, and for refuse without the late picture: counted from the first hand picture the two held grips m1 and f1 would have been refused (A2 of the specification)."""
    v = env.get(SWITCH, '')
    if v not in ('', 'print', 'refuse'):
        raise ValueError('%s must be print, refuse or unset (got %r)' % (SWITCH, v))
    if v == 'refuse' and env.get('TRIM_RUN_B_LATE_PICTURE') in (None, '', 'off'):
        raise ValueError('%s=refuse needs the late picture (TRIM_RUN_B_LATE_PICTURE): the movement is counted from it' % SWITCH)
    return v


class MovedInTheHand:
    """sp: the pinned planner module, geo: its Geometry with the links of this grip."""

    def __init__(self, sp, geo):
        self.sp, self.geo = sp, geo
        self.name = lambda g: geo.m.body(geo.m.geom_bodyid[g]).name
        self.free_links = [g for g in geo.hand if self.name(g) not in geo.grasp_links]
        p = geo.part_points()
        self.corners, self.front = p[ConvexHull(p).vertices], np.array([[p[:, 0].max(), 0., 0.]])      # front: middle of the end face that goes into the slot first
        self.less_mm = float(sp.RULE_MM['hand_links'])

    def to_hand(self, W, posture):
        """Smallest distance [mm] of the part to the links that do not hold it, and that link."""
        sp, geo = self.sp, self.geo
        q = .5 * (geo.lo + geo.hi)                          # the pose of the arm does not matter: part, fingers and wrist move as one
        po = {k: float(posture[k]) for k in geo.posture_joints}
        p, R, _ = geo.fk(q, po, np.eye(4))
        sp.set_row(geo, q, po, np.zeros(3), np.array([1., 0., 0., 0.]), sp.rigid(R[0], p[0]) @ np.asarray(W, float))
        v, pair = geo.dist(geo.part, self.free_links)
        return 1e3 * float(v), self.name(pair[1])

    @staticmethod
    def way_mm(points, first, second):
        a, b = np.asarray(first, float), np.asarray(second, float)
        return 1e3 * float(np.linalg.norm(points @ (b[:3, :3] - a[:3, :3]).T + b[:3, 3] - a[:3, 3], axis=1).max())

    def __call__(self, first, posture, second):
        """first: part pose of the late picture and posture of that moment (joint name to angle); second: part pose of the picture before leg 1."""
        room, link = self.to_hand(first, posture)
        moved = self.way_mm(self.corners, first, second)
        turn = np.asarray(second, float)[:3, :3] @ np.asarray(first, float)[:3, :3].T
        axis = np.array([turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0], turn[1, 0] - turn[0, 1]])
        r = dict(moved_mm=moved, limit_mm=room - self.less_mm, part_to_hand_mm=room, less_mm=self.less_mm, link=link, front_mm=self.way_mm(self.front, first, second), turn_deg=float(np.degrees(np.arctan2(np.linalg.norm(axis), np.trace(turn) - 1.))))
        if not np.isfinite([v for v in r.values() if not isinstance(v, str)]).all():
            raise ValueError('movement of the part: value not finite')
        return r


def words(r):
    """One line for the log and the end text."""
    return 'movement of the part in the turn: farthest corner %.2f mm, limit %.2f mm (part to hand %.2f mm at %s, less %.1f); front %.2f mm, turn %.2f deg' % (r['moved_mm'], r['limit_mm'], r['part_to_hand_mm'], r['link'], r['less_mm'], r['front_mm'], r['turn_deg'])
