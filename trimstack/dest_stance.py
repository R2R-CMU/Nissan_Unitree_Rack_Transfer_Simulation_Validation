"""Destination-stance base estimate from head-camera frames (NOTES 39bm). DEVELOPMENT, default unused.

Estimates the robot base (x, y, yaw) in the rack frame (world axes) while the right arm holds a raised part.
Inputs per frame only: head depth (and optional RGB), encoders, IMU roll and pitch, pelvis height from encoder
kinematics, and an optional in-hand estimate of the held part relative to the wrist. Static inputs: a robot model
(kinematics and CAD of the robot and the held part), a rack CAD description (plate and post geometry, front plane),
a tag layout and a calibration record. No simulator state, segmentation, true pose or object identifier is an
argument. Odometry is not an input, so there is no odometry fallback; a value that cannot be measured is refused.

Sources, reported per axis:
- x and yaw come from the rack front plane (rack_front, the engine's destination fit with a level, yaw-free
  attitude). The body frame is the world frame in yaw, so the plane angle is the yaw relative to the rack, and the
  plane distance is -x of the base.
- y is not taken from the depth fit: the front band of this rack is continuous (header front), the divider strips do
  not resolve, and the end-post edge is ambiguous between the two posts without a prior (39bm finding). y comes from
  the tag board only (mode 'tags' or 'both'); a depth-only result is refused as lateral_not_observable.
- tags (optional, mode 'tags' or 'both'): a rack AprilTag board, PnP through start_tag.estimate_body_pose.

Masks are policy-side: the robot alone and the held part alone are rendered from encoders and the in-hand estimate,
and pixels within MASK_M of those renders are removed before the plane fit.

Frames are fused: at least FRAMES_MIN accepted frames, median per axis, and refusal when frames disagree.
"""
from dataclasses import dataclass, field
from typing import Optional, Sequence

import mujoco as mj
import numpy as np

from . import start_tag as tagmod
from .navigation import _body_points
from .unloaded_dock import NOMINAL_NOISE, plane_band, rack_front
from .vision import intrinsics

SEEDS = (-0.70, -0.525, -0.35, -0.175, 0.0, 0.175)   # heading seeds, -40 to +10 deg; each vote window is +/-6 deg (rack_front)
SEEDS_ONE = (0.0,)                           # the engine's single-seed fit
MASK_M = 0.02                                 # policy-side mask band (robot and held part)
FRAMES_MIN = 3
AGREE_M = 0.010                               # fused-frame and seed agreement, metres
AGREE_RAD = float(np.radians(1.0))
HEIGHT_SIGMA_M = 0.002                        # pelvis height from encoder kinematics (assumed sigma, documented)


@dataclass
class Frame:
    depth: np.ndarray                 # (H, W) metres, 0 or out of range = invalid
    joints: np.ndarray                # (43,) encoder joint positions in model order
    height_m: float                   # pelvis height above the floor from encoder kinematics
    roll_rad: float                   # IMU roll
    pitch_rad: float                  # IMU pitch (yaw not used)
    rgb: Optional[np.ndarray] = None  # (H2, W2, 3) uint8 head RGB, needed for tags
    hand_T_part: Optional[np.ndarray] = None   # 4x4 held part in the wrist frame (in-hand estimate), for the part mask


@dataclass
class Policy:
    """Robot-only kinematics and CAD for the policy side. Built by make_policy from a robot model copy."""
    model: object
    data: object
    camera: str
    hand_body: str
    held_body: str
    held_qadr: int
    robot_geoms: np.ndarray
    held_geoms: np.ndarray
    renderer: object = None
    shape: tuple = (270, 480)


def make_policy(xml_path, camera, hand_body, held_body, robot_geoms, held_geoms, shape=(270, 480)):
    """Policy-side view of a robot model loaded from its own XML (a private copy, so the caller's model is untouched).
    Geom groups are set so that robot and held-part geoms can be rendered alone for the masks. Ids are CAD structure."""
    m = mj.MjModel.from_xml_path(str(xml_path))
    m.geom_group[:] = 5
    m.geom_group[np.asarray(robot_geoms, int)] = 0
    m.geom_group[np.asarray(held_geoms, int)] = 1
    jid = m.body_jntadr[m.body(held_body).id]
    return Policy(model=m, data=mj.MjData(m), camera=camera, hand_body=hand_body, held_body=held_body,
                  held_qadr=int(m.jnt_qposadr[jid]), robot_geoms=np.asarray(robot_geoms, int),
                  held_geoms=np.asarray(held_geoms, int), shape=shape)


def rack_cad(model, plate_names, post_names, front_x=0.):
    """Lateral lattice and front plane from rack CAD (a model of the rack geometry, not simulator state).

    plate_names: thin plates seen edge-on from the front (dividers and cheeks); post_names: posts. The lattice is
    the list of plate and post centres in the rack frame (y). front_x: rack front plane (x = 0 for both racks)."""
    ys = []
    for n in list(plate_names) + list(post_names):
        ys.append(float(model.geom(n).pos[1]))
    return dict(front_x=float(front_x), plate_y=np.sort(np.asarray(ys, float)), n_plates=len(plate_names), n_posts=len(post_names))


def _level_quat(roll, pitch):
    cr, sr, cp, sp = np.cos(roll / 2), np.sin(roll / 2), np.cos(pitch / 2), np.sin(pitch / 2)
    return np.array([cr * cp, sr * cp, cr * sp, -sr * sp])   # wxyz, yaw zero


def _set_pose(pol, fr):
    d = pol.data
    d.qpos[:] = 0.
    d.qpos[2] = 0.   # rack_front gates z relative to the pelvis (pelvis z = 0 as in its own caller); height is not used
    d.qpos[3:7] = _level_quat(fr.roll_rad, fr.pitch_rad)
    d.qpos[7:50] = fr.joints
    mj.mj_kinematics(pol.model, d)
    mj.mj_camlight(pol.model, d)


def _render(pol, shape, group_on):
    if pol.renderer is None:
        pol.renderer = mj.Renderer(pol.model, height=shape[0], width=shape[1], max_geom=8000)
    opt = mj.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[group_on] = 1
    pol.renderer.update_scene(pol.data, camera=pol.camera, scene_option=opt)
    pol.renderer.enable_depth_rendering()
    try:
        return pol.renderer.render().copy()
    finally:
        pol.renderer.disable_depth_rendering()


def _masks(pol, fr, depth):
    """Pixels removed before the plane fit: the robot alone and the held part alone (policy-side renders)."""
    keep = depth > .15
    keep &= depth < 3.
    robot = _render(pol, pol.shape, 0)
    rob_ok = (robot > .15) & (robot < 3.)
    keep &= ~(rob_ok & (np.abs(depth - robot) < MASK_M))
    if fr.hand_T_part is not None:
        d = pol.data
        T_wrist = np.eye(4)
        T_wrist[:3, :3] = d.body(pol.hand_body).xmat.reshape(3, 3)
        T_wrist[:3, 3] = d.body(pol.hand_body).xpos
        T = T_wrist @ np.asarray(fr.hand_T_part, float)
        d.qpos[pol.held_qadr:pol.held_qadr + 3] = T[:3, 3]
        q = np.zeros(4)
        mj.mju_mat2Quat(q, T[:3, :3].ravel())
        d.qpos[pol.held_qadr + 3:pol.held_qadr + 7] = q
        mj.mj_kinematics(pol.model, d)
        part = _render(pol, pol.shape, 1)
        part_ok = (part > .15) & (part < 3.)
        keep &= ~(part_ok & (np.abs(depth - part) < MASK_M))
        _set_pose(pol, fr)      # restore the pose used by the fit
    return keep


def choose_candidate(cands):
    """Strongest seed fit (most band points). None when a different plane (yaw more than 1 deg away) has more than
    0.8 times its band points: that is ambiguous and the frame is refused."""
    if not cands:
        return None
    ordered = sorted(cands, key=lambda c: -c['n_band'])
    best = ordered[0]
    for c in ordered[1:]:
        if abs(c['yaw'] - best['yaw']) > np.radians(1.) and c['n_band'] > 0.8 * best['n_band']:
            return None
    return best


def depth_fit(pol, fr, cad, seeds, calibration, masks=True):
    """One frame: x and yaw from the plane fit. y is None (not observable from depth here). Returns a dict.

    Every seed gives a plane fit. The candidate with the most band points is taken and must beat the next candidate
    (yaw more than 1 deg different) by 0.8 times its band points, else the frame is refused as seed_ambiguous. calibration['x_bias_m'] is the measured plane-distance offset (zero-noise
    check); it is a constant, never fitted per cell."""
    depth = np.asarray(fr.depth, np.float32).copy()
    _set_pose(pol, fr)
    if masks:
        keep = _masks(pol, fr, depth)
        depth[~keep] = 0.
    m, d = pol.model, pol.data
    f_px = intrinsics(depth.shape)[0, 0]
    cands, fails = [], []
    for s in seeds:
        hit = rack_front(m, d, depth, float(calibration['nominal_range_m']), float(s), noise_spec=NOMINAL_NOISE)
        if hit is None:
            fails.append('no_plane')
            continue
        b, a = float(hit[0]), float(hit[1])
        Q, zQ = _body_points(d, depth, float(calibration['nominal_range_m']))
        band = np.abs(Q[:, 0] * np.cos(a) - Q[:, 1] * np.sin(a) - b) < plane_band(zQ, f_px, NOMINAL_NOISE, .0025)
        cands.append(dict(seed=float(s), n_band=int(band.sum()), x=float(cad['front_x'] - b + calibration.get('x_bias_m', 0.)),
                          yaw=float(calibration['yaw_sign'] * a)))
    if not cands:
        return dict(ok=False, x=None, y=None, yaw=None, reason='depth:' + ','.join(sorted(set(fails)) or ['no_fit']))
    best = choose_candidate(cands)
    if best is None:
        return dict(ok=False, x=None, y=None, yaw=None, reason='depth:seed_ambiguous')
    # Lateral (y) is not observable from the plane fit in this geometry: the front band is continuous (header front)
    # and the lattice strips do not resolve (39bm finding). y stays None and the depth path refuses y explicitly.
    return dict(ok=True, x=best['x'], y=None, yaw=best['yaw'], y_source=None, seed=best['seed'],
                n_candidates=len(cands), reason='depth:lateral_not_observable')


def tag_fit(pol, fr, layout, calibration):
    """One frame: base pose from the rack tag board (PnP). None when no tag is seen."""
    if fr.rgb is None:
        return None
    _set_pose(pol, fr)
    d = pol.data
    rgb = fr.rgb
    K = intrinsics(rgb.shape[:2])
    cam = d.cam(pol.camera)
    out = tagmod.estimate_body_pose(rgb, K, cam.xmat, cam.xpos, layout)
    if out is None:
        return None
    T, n, rms = out
    if n < 1:
        return None
    x, y, yaw = tagmod.pose_xy_yaw(T)
    return dict(x=x, y=y, yaw=yaw, n=n, rms_px=rms)


def estimate(frames: Sequence[Frame], *, policy: Policy, cad: dict, calibration: dict, mode='both',
             tag_layout=None, seeds=SEEDS):
    """Fused base pose in the rack frame, every axis refused unless measured.

    mode 'depth': x and yaw from the plane fit; y is not observable from depth, so the result is refused as
    lateral_not_observable (per-axis values are still returned in the frame records).
    mode 'tags': x, y, yaw from the rack tag board (PnP) on each frame.
    mode 'both': depth x and yaw, and tags for all axes when seen; the depth x and yaw must agree with the tags
    within AGREE_M and AGREE_RAD, else the frame is refused as both:tags_disagree. y comes from tags only.
    Returns ok, reason, x_m, y_m, yaw_rad, cov (3x3 scatter over accepted frames), source per axis, per-frame
    records. Odometry is never an input and never substituted.
    """
    if mode not in ('depth', 'tags', 'both'):
        raise ValueError('mode must be depth, tags or both')
    if mode in ('tags', 'both') and tag_layout is None:
        raise ValueError('tag modes need a tag layout')
    rec, acc = [], []
    for fr in frames:
        if not isinstance(fr, Frame):
            raise TypeError('frames must be Frame records')
        r = dict(ok=False, reason='', x=None, y=None, yaw=None, sources={}, depth=None, tag=None)
        dfit = None
        if mode in ('depth', 'both'):
            dfit = depth_fit(policy, fr, cad, seeds, calibration)
            r['depth'] = dfit
        tfit = tag_fit(policy, fr, tag_layout, calibration) if mode in ('tags', 'both') else None
        r['tag'] = tfit
        if mode == 'tags':
            if tfit is None:
                r['reason'] = 'tags:not_seen'
            else:
                r.update(x=tfit['x'], y=tfit['y'], yaw=tfit['yaw'], sources=dict(x='tags', y='tags', yaw='tags'))
        elif mode == 'depth':
            if not dfit['ok']:
                r['reason'] = dfit['reason']
            else:
                r.update(x=dfit['x'], yaw=dfit['yaw'], sources=dict(x='depth', yaw='depth'))
                r['reason'] = 'depth:lateral_not_observable'
        else:  # both
            if not dfit['ok']:
                r['reason'] = dfit['reason']
            elif tfit is None:
                r['reason'] = 'both:tags_not_seen'
            else:
                dx = abs(tfit['x'] - dfit['x'])   # depth gives x and yaw only; y is tag-only
                dyaw = abs(np.arctan2(np.sin(tfit['yaw'] - dfit['yaw']), np.cos(tfit['yaw'] - dfit['yaw'])))
                if dx > AGREE_M or dyaw > AGREE_RAD:
                    r['reason'] = 'both:tags_disagree'
                else:
                    r.update(x=tfit['x'], y=tfit['y'], yaw=tfit['yaw'],
                             sources=dict(x='tags', y='tags', yaw='tags'))
        if mode != 'depth':
            r['ok'] = all(r[k] is not None for k in ('x', 'y', 'yaw'))
            if not r['ok'] and not r['reason']:
                r['reason'] = 'incomplete'
        rec.append(r)
        if r['ok'] or (mode == 'depth' and r['x'] is not None):
            acc.append(r)
    out = dict(ok=False, reason='', x_m=None, y_m=None, yaw_rad=None, cov=None, source=None,
               n_frames=len(frames), n_accepted=len(acc), frames=rec)
    if mode == 'depth':
        # per-axis fusion of x and yaw only; y is never reported from depth, so ok stays False
        out['reason'] = 'lateral_not_observable'
        if len(acc) >= FRAMES_MIN:
            Xd = np.array([[r['x'], r['yaw']] for r in acc])
            med = np.median(Xd, axis=0)
            spread_ok = np.max(np.abs(Xd[:, 0] - med[0])) <= AGREE_M and np.max(np.abs(Xd[:, 1] - med[1])) <= AGREE_RAD
            out.update(x_m=float(med[0]) if spread_ok else None, yaw_rad=float(med[1]) if spread_ok else None,
                       source=dict(x='depth', yaw='depth'))
            if not spread_ok:
                out['reason'] = 'frames_disagree'
        return out
    if len(acc) < FRAMES_MIN:
        out['reason'] = 'too_few_frames:%d<%d' % (len(acc), FRAMES_MIN)
        return out
    X = np.array([[r['x'], r['y'], r['yaw']] for r in acc])
    med = np.median(X, axis=0)
    dev = np.abs(X - med)
    if np.max(dev[:, :2]) > AGREE_M or np.max(dev[:, 2]) > AGREE_RAD:
        out['reason'] = 'frames_disagree'
        return out
    out.update(ok=True, reason='fused', x_m=float(med[0]), y_m=float(med[1]), yaw_rad=float(med[2]),
               cov=np.cov(X.T).reshape(3, 3), source=dict(acc[0]['sources']))
    return out
