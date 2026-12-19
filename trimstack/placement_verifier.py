"""Policy-side placement verifier (DEVELOPMENT, default off; gate pending).

After release, decide from permitted inputs only whether the part is placed in its destination opening:
  placed / not placed / uncertain.

Inputs (policy side): one head-camera RGB frame and depth (g1_head_rgb), the encoder posture of the robot
(50 values; the root part is a stand-in for the onboard pelvis estimate), the frame time, the public design
(scene.json slot and part metadata) and the part CAD model (a fit, no markers on the part).
Never read here: the simulator part pose, place_eval, renderer segmentation IDs or any key named truth_*.

Geometry is the opening frame of scene.json: x from the mouth plane into the rack (0 to depth), |y| <= width/2,
z from the floor (0 to height). Stability over the final 0.5 s and the robot-contact check are NOT observable
from one frame and are reported as limitations, not decided here.
"""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import vision

PARTNER_NEED_MM = 29.9          # the same design rule as the evaluator (Amendment 10 revision A)
LEAN_TOL_MM = 1.                # the same lean tolerance as place_eval


def _slot_frame(verts, T_world_part, slot):
    P = verts @ T_world_part[:3, :3].T + T_world_part[:3, 3]
    return P - np.array([float(slot['pos'][0]), float(slot['pos'][1]), float(slot['floor_m'])])


def pose_from_fit(root, dest, frame, q50, part_id):
    """Part pose in the world frame from one frame, or None with the reason (vision refusal)."""
    slots, parts = vision._design(str(Path(root).resolve()))
    spec = vision.make_spec(root, dest, q50, now_s=frame['t_end'], frame_s=frame['t_end'])
    spec['cad'] = parts[part_id]
    est = vision.estimate(frame['rgb'], frame['depth'], spec)
    if not est['ok']:
        return None, est.get('reason', 'refused'), est
    T_cam_rack = np.asarray(spec['T_camera_rack'], float)
    T_cam_part = np.asarray(est['T_camera_part'], float)
    T_rack_part = np.linalg.inv(T_cam_rack) @ T_cam_part
    return T_rack_part, 'registered', est


def decide(frame, root, dest, part_id, margin_mm=0.0, uncertain_band_mm=None):
    """Return a dict with decision in {placed, not placed, uncertain} and the measured geometry.

    margin_mm: tolerance on the inside and partner tests (set on dev runs only).
    uncertain_band_mm: when the geometry is within this band of a limit, decide uncertain (set on dev runs only).
    """
    slots, parts = vision._design(str(Path(root).resolve()))
    slot = slots[dest]
    part = parts[part_id]
    verts = vision._cad(str(Path(root) / part['visual']))[0]
    T, reason, est = pose_from_fit(root, dest, frame, frame['q50'], part_id)
    if T is None:
        return dict(decision='uncertain', reason=reason)
    P = _slot_frame(verts, T, slot)
    lo, hi = P.min(0), P.max(0)
    depth, width, height = slot['size']
    tol = margin_mm * 1e-3
    band = (uncertain_band_mm or 0.0) * 1e-3
    inside = bool(np.all(lo >= [-tol, -width/2 - tol, -tol]) and
                  np.all(hi <= [depth + tol, width/2 + tol, height + tol]))
    # lean rule as in the evaluator: the part leans on the wall with the smaller gap; the partner gap is the
    # gap on the opposite side (LEAN_TOL_MM as in place_eval)
    clr_left, clr_right = width/2 - hi[1], lo[1] + width/2
    if clr_left*1e3 < LEAN_TOL_MM and clr_left <= clr_right:
        partner_free = clr_right
    elif clr_right*1e3 < LEAN_TOL_MM:
        partner_free = clr_left
    else:
        partner_free = max(clr_left, clr_right)
    geometry = dict(setback_mm=round(float(lo[0]*1e3), 2), partner_free_mm=round(float(partner_free*1e3), 2),
                    inside=inside, sigma_y_mm=est.get('sigma_y_mm'), split_mm=est.get('split_mm'),
                    confidence=est.get('confidence'))
    near = (abs(lo[0]) < band or abs(hi[0] - depth) < band or abs(partner_free*1e3 - PARTNER_NEED_MM) < uncertain_band_mm
            if uncertain_band_mm is not None else False)
    if near:
        return dict(decision='uncertain', reason='within uncertainty band of a design limit', **geometry)
    placed = inside and lo[0] >= -tol and partner_free*1e3 >= PARTNER_NEED_MM
    return dict(decision='placed' if placed else 'not placed', reason='geometry', **geometry)
