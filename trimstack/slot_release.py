"""Release pose of a part in a slot, the third goal after full depth: free width beside the part after it has settled. Development, planning data.

Released in the slot, the part tips against one wall (the leaning wall). The placement rule needs 29.9 mm free on the other side. How much is
left depends on the pose at the release; it comes from free settling runs (rack and part only, no robot, no hand), made once per part and slot
width in the simulator, as an offline step like the grasp library. Nothing is computed here beyond these runs: no extrapolation.

Rule (coordinator, 2026-12-23): "The rule of registration settle_w25_v4 holds, because it was fixed before the results: the pose itself >= 31.5 mm
AND every case of the tolerance box >= 29.9 mm (placement rule). My '31 mm worst case' of today was a wrong shortening of it and is withdrawn."
So no limit was loosened after a refusal.

yaw, roll [deg]: part against level and parallel to the slot, attitude = Rz(yaw) Ry(pitch) Rx(roll) R_LEVEL; positive roll = top towards the
leaning wall of D01. side [mm]: part origin from the zero of the runs towards the leaning wall. Pitch of +-1 deg changed the result by at
most 0.25 mm and is not an input."""
import itertools

import numpy as np
from scipy.spatial.transform import Rotation as Rot

POSE_MIN, BOX_MIN = 31.5, 29.9                   # free width [mm]: of the pose itself, of every case of the tolerance box
BOX = dict(yaw=0.5, side=2.0, roll=0.5)          # tolerance box [deg, mm, deg]; roll is ASSUMED (one recording, 0.40 deg off level) until the wrist measurement gives a spread
YAW_RANGE, SIDE_RANGE, SIDE_STEP = (0.0, 1.0), (3.0, 7.0), 0.5
EDGE = 1e-6

# Free width [mm] after settling, S15 in D01 (135 mm wide), 60 runs: turn (rows) x side x roll. zero: part pose of the runs with turn, shift and
# roll 0 (end of run 2b-1, walk 25). Sources: review-settle/sim1.json and sim2.json (turn, side 3 to 7), settle_s9_v1.json (side 9); of repeated
# runs the smaller value (they differ by 0.01 mm). interp_mm: largest difference of the table to a run between its cells (4 runs); near turn -2 and side 7 to 9 the
# part turns while it falls and the values are not monotonic.
RUNS = {('part_S15', 'D01'): dict(
    wall='target_divider_D01', middle_m=-0.2475, sign=-1.0, zero=dict(yaw=1.977, origin_mm=0.292, roll=-0.396), interp_mm=0.9,
    turn=(-2.0, -1.5, -1.0), side=(3.0, 5.0, 7.0, 9.0), roll=(-1.5, -1.0, 0.0, 1.0, 1.5),
    free=(((36.14, 35.52, 34.19, 32.91, 32.26), (34.94, 35.56, 35.93, 34.63, 33.98), (32.56, 33.15, 35.96, 35.59, 35.72), (35.17, 33.87, 33.05, 35.38, 35.96)),
          ((34.61, 33.95, 32.59, 31.29, 30.62), (36.37, 35.72, 34.35, 33.04, 32.38), (38.12, 37.46, 36.12, 34.80, 34.14), (38.68, 38.98, 37.86, 36.56, 35.91)),
          ((33.17, 32.51, 30.96, 29.93, 29.26), (34.76, 34.10, 32.73, 31.41, 30.75), (36.54, 35.87, 34.52, 33.18, 32.52), (38.32, 37.65, 36.28, 34.95, 34.31))))}


class NoSettlingData(LookupError):
    """No settling runs for this part, slot or pose."""


def table(part, slot):
    if (part, slot) not in RUNS:
        raise NoSettlingData('no settling runs for %s in %s' % (part, slot))
    return RUNS[part, slot]


def axes(t):
    """Nodes of the table as yaw [deg], side [mm], roll [deg]."""
    return np.array(t['turn']) + t['zero']['yaw'], np.array(t['side']), np.array(t['roll']) + t['zero']['roll']


def pose_of(part, slot, T, level):
    """(yaw, side, roll) of a part pose T in the rack frame; level: attitude of the level part."""
    t = table(part, slot); e = Rot.from_matrix(T[:3, :3] @ level.T).as_euler('ZYX', degrees=True); return float(e[0]), float(1e3 * t['sign'] * (T[1, 3] - t['middle_m']) - t['zero']['origin_mm']), float(e[2])


def origin_y(part, slot, side):
    """y of the part origin [m] for a side value."""
    t = table(part, slot); return t['middle_m'] + t['sign'] * 1e-3 * (side + t['zero']['origin_mm'])


def free_width(part, slot, yaw, side, roll):
    """Expected free width [mm] beside the settled part: linear between the runs, NoSettlingData outside them. Numbers or arrays."""
    t = table(part, slot); V = np.array(t['free'], float); at = []
    for x, X, n in zip(np.broadcast_arrays(yaw, side, roll), axes(t), ('yaw', 'side', 'roll')):
        if not (x.min() >= X[0] - EDGE and x.max() <= X[-1] + EDGE):                 # also refuses a value that is not a number
            raise NoSettlingData('%s %.3f to %.3f outside the runs %.3f to %.3f' % (n, x.min(), x.max(), X[0], X[-1]))
        i = np.clip(np.searchsorted(X, x) - 1, 0, len(X) - 2); at.append((i, np.clip((x - X[i]) / (X[i + 1] - X[i]), 0, 1)))
    f = sum(np.prod([w if c else 1 - w for c, (_, w) in zip(corner, at)], axis=0) * V[tuple(i + c for c, (i, _) in zip(corner, at))] for corner in itertools.product((0, 1), repeat=3))
    return float(f) if np.ndim(f) == 0 else f


def worst(part, slot, yaw, side, roll, box=BOX):
    """Smallest free width in the whole tolerance box, corners included, and where. The table is linear in every variable between its nodes, so
    the smallest value lies at a corner of the box or at a node inside it."""
    pts = [sorted({x - box[n], x + box[n]} | {float(k) for k in X if x - box[n] < k < x + box[n]}) for x, X, n in zip((yaw, side, roll), axes(table(part, slot)), ('yaw', 'side', 'roll'))]
    P = np.array(list(itertools.product(*pts))); f = free_width(part, slot, *P.T); i = int(f.argmin()); return float(f[i]), tuple(float(x) for x in P[i])


def judge(part, slot, yaw, side, roll, box=BOX, pose_min=POSE_MIN, box_min=BOX_MIN):
    """Both limits for one release pose: dict expected_mm, worst_mm, worst_at, ok, refusal (value, limit, text). NoSettlingData if the box leaves the runs."""
    e = free_width(part, slot, yaw, side, roll); w, at = worst(part, slot, yaw, side, roll, box)
    bad = (e, pose_min, 'the pose itself') if not e >= pose_min else (w, box_min, 'yaw %.2f deg, side %.1f mm, roll %.2f deg inside the tolerance box' % at) if not w >= box_min else None
    return dict(yaw_deg=float(yaw), side_mm=float(side), roll_deg=float(roll), expected_mm=e, worst_mm=w, worst_at=at, ok=bad is None, refusal=bad)


def choose(part, slot, roll, wall_gap, gap_need, box=BOX, yaws=YAW_RANGE, sides=SIDE_RANGE, pose_min=POSE_MIN, box_min=BOX_MIN):
    """Release pose with the largest worst case among all poses that keep both limits and the drift rule. roll: measured roll of the part [deg], it
    is kept, not levelled. wall_gap(yaw, side): distance to the leaning wall [mm]; gap_need: what the drift rule asks for at the release [mm].
    Returns judge() with wall_gap_mm, gap_need_mm, and rule = None or the name of the refusal."""
    t = table(part, slot); Y = [y for y in np.unique(np.r_[np.arange(yaws[0], yaws[1] + 1e-9, 0.1), axes(t)[0]]) if yaws[0] <= y <= yaws[1]]; all_, why = [], None
    for y, s in itertools.product(Y, np.arange(sides[0], sides[1] + 1e-9, SIDE_STEP)):
        try:
            j = judge(part, slot, y, s, roll, box, pose_min, box_min)
        except NoSettlingData as e:
            why = why or str(e); continue
        j.update(wall_gap_mm=float(wall_gap(y, s)), gap_need_mm=float(gap_need)); all_.append(j)
    if not all_:
        return dict(ok=False, rule='free width', roll_deg=float(roll), refusal=(None, None, 'no settling data: ' + str(why)))
    near = [j for j in all_ if j['wall_gap_mm'] >= gap_need]
    if not near:
        j = max(all_, key=lambda j: j['wall_gap_mm']); return dict(j, ok=False, rule='wall gap at the release', refusal=(j['wall_gap_mm'], gap_need, 'drift rule'))
    j = max([j for j in near if j['ok']] or near, key=lambda j: (j['worst_mm'], j['expected_mm'])); return dict(j, rule=None if j['ok'] else 'free width')
