"""Evaluator-only placement score for a short trim released in a destination opening (Amendment 10, revision A).

Simulation only. This module reads simulator truth (the part's free-joint pose history and its vertices). It must
never be imported by the policy process (trimstack/policy.py and anything it imports): test_place_eval checks that.

Criterion (the release pair criterion reduced to one part, as in the hand-free settle study
/home/r2r/nissan-dev-Dvv5A9WN/settle_study.py, and Amendment 10 revision A):
  - correct opening: the settled part lies inside the ordered opening, not another one;
  - inside: every part vertex inside the opening box (slot frame: x from the mouth plane into the rack, y about the
    opening centre, z above the opening floor), 0.5 mm tolerance; this includes 'no forward overhang' (x >= 0);
  - stable: over the final 0.5 s the origin path spans < 2 mm and the attitude changes < 1 degree;
  - released: no robot geom touches the part at the end;
  - no solver warnings;
  - partner side clear: the settled part leaves >= 29.9 mm on the side opposite the wall it leans on.
'placed' requires every item. The orientation error to the Amendment 10 pose (roll 90, yaw 0) is reported only;
right_orientation stays a human-review item (KPI.md).
"""
import numpy as np

WALL_TOL_M = .0005
STABLE_MM, STABLE_DEG, STABLE_WINDOW_S = 2., 1., .5
LEAN_TOL_MM = 1.
PARTNER_NEED_MM = 29.9           # Amendment 10 revision A
NOMINAL_QUAT = (0.7071067811865476, 0.7071067811865476, 0., 0.)   # roll 90, yaw 0 (wxyz)


def _mat(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def _angle_deg(qa, qb):
    return float(np.degrees(2*np.arccos(np.clip(abs(float(np.dot(np.asarray(qa, float)/np.linalg.norm(qa),
                                                                  np.asarray(qb, float)/np.linalg.norm(qb)))), 0., 1.))))


def slot_frame_points(verts, pose, slot):
    """Part vertices (body frame) at a free-joint pose [x y z qw qx qy qz], in the opening frame of scene.json slot."""
    P = np.asarray(verts, float) @ _mat(pose[3:7]).T + np.asarray(pose[:3], float)
    return P - np.array([float(slot['pos'][0]), float(slot['pos'][1]), float(slot['floor_m'])])


def containing_slot(verts, pose, slots):
    """Id of the opening whose box contains the most part vertices (None if no vertex is inside any opening)."""
    best, n_best = None, 0
    for s in slots:
        P = slot_frame_points(verts, pose, s)
        d, w, h = s['size']
        n = int(np.sum((P[:, 0] >= -WALL_TOL_M) & (P[:, 0] <= d+WALL_TOL_M) & (np.abs(P[:, 1]) <= w/2+WALL_TOL_M)
                       & (P[:, 2] >= -WALL_TOL_M) & (P[:, 2] <= h+WALL_TOL_M)))
        if n > n_best:
            best, n_best = s['id'], n
    return best


def score(verts, times, poses, slot, slots=(), robot_touching=False, warnings=0):
    """Score one placement.

    verts: (N,3) part vertices in the part body frame; times: (K,) s; poses: (K,7) free-joint poses (truth);
    slot: the ordered opening (scene.json dict); slots: every destination opening (for the correct-opening check);
    robot_touching: any robot geom in contact with the part at the final sample; warnings: solver warnings.
    """
    times, poses = np.asarray(times, float), np.asarray(poses, float)
    if len(times) != len(poses) or len(times) < 2:
        raise ValueError('need a pose history')
    if times[-1] - times[0] < STABLE_WINDOW_S - 1e-9:
        raise ValueError('pose history shorter than the 0.5 s stability window')
    final = poses[-1]
    win = poses[times >= times[-1] - STABLE_WINDOW_S]
    span_mm = float(np.linalg.norm(np.ptp(win[:, :3], axis=0)) * 1e3)
    ang_deg = max(_angle_deg(q, final[3:7]) for q in win[:, 3:7])
    P = slot_frame_points(verts, final, slot)
    lo, hi = P.min(0), P.max(0)
    depth, width, height = slot['size']
    inside = bool(np.all(lo >= [-WALL_TOL_M, -width/2-WALL_TOL_M, -WALL_TOL_M]) and
                  np.all(hi <= [depth+WALL_TOL_M, width/2+WALL_TOL_M, height+WALL_TOL_M]))
    no_overhang = bool(lo[0] >= -WALL_TOL_M)
    clr_left, clr_right = width/2 - hi[1], lo[1] + width/2      # +Y wall gap, -Y wall gap (m)
    if clr_left*1e3 < LEAN_TOL_MM and clr_left <= clr_right:
        lean, partner_free = 'left (+Y)', clr_right
    elif clr_right*1e3 < LEAN_TOL_MM:
        lean, partner_free = 'right (-Y)', clr_left
    else:
        lean, partner_free = 'none', max(clr_left, clr_right)
    where = containing_slot(verts, final, slots) if slots else slot['id']
    stable = bool(span_mm < STABLE_MM and ang_deg < STABLE_DEG)
    partner_ok = bool(partner_free*1e3 >= PARTNER_NEED_MM)
    out = dict(slot=slot['id'], settled_in=where, correct_opening=where == slot['id'], inside=inside,
               no_overhang=no_overhang, stable=stable, released=not robot_touching, warnings=int(warnings),
               final_half_second_span_mm=round(span_mm, 3), final_half_second_angle_deg=round(ang_deg, 3),
               bounds_slot_mm=dict(lo=(lo*1e3).round(2).tolist(), hi=(hi*1e3).round(2).tolist()),
               lean_side=lean, partner_free_width_mm=round(float(partner_free*1e3), 2), partner_side_clear=partner_ok,
               mouth_setback_mm=round(float(lo[0]*1e3), 2),
               orientation_error_deg=round(_angle_deg(final[3:7], NOMINAL_QUAT), 2),
               right_orientation='pending human review (KPI.md)')
    out['placed'] = bool(out['correct_opening'] and inside and stable and out['released'] and warnings == 0 and partner_ok)
    out['failed'] = [k for k in ('correct_opening', 'inside', 'stable', 'released', 'partner_side_clear')
                     if not out[k]] + (['warnings'] if warnings else [])
    return out
