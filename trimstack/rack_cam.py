"""Rack-mounted depth camera that observes the robot along the aisle (navigation channel, flag OFF by default).

Physical setup (simulated): one RGB-D camera on a bracket at the aisle end of the source rack, 1.30 m high,
looking down the aisle toward the walk line. It sees the robot body; the robot carries no marker.

Policy side (estimate): background subtraction against an empty-aisle depth map captured once at calibration,
back-projection with the NOMINAL extrinsics, and the centre of the robot's x extent in the torso band.
Evaluator side (scene only): the physical camera pose differs from nominal by a per-seed calibration error
(+-2 mm, +-0.5 deg), and the depth frames carry noise, dropout and latency (applied by navigation.run).

Only the nominal pose, the intrinsics and the calibration background are used by the estimator. Truth is never read.
"""
import mujoco as mj
import numpy as np
from pathlib import Path

from .vision import intrinsics

POS = np.array([0.05, 0.02, 1.30])          # bracket on the source rack's aisle end (metres, world)
TARGET = np.array([-1.0, 0.8, 0.85])        # optical axis aim, through the walk line
CAM_NAME = 'rack_cam'
FOVY = 42.                                  # same lens as the head camera
SHAPE = (270, 480)                         # the navigation renderer size (same as the head depth frames)
TORSO_Z = (.80, 1.25)                       # world z band of the robot torso and hips
MIN_POINTS = 300                            # fewer robot points than this: no estimate
BG_MARGIN_M = .05                           # a pixel closer than the background by this much is robot
DEPTH_RANGE = (.10, 8.)


def _xyaxes(pos, target):
    fwd = (target - pos) / np.linalg.norm(target - pos)
    xa = np.cross(fwd, np.array([0., 0., 1.]))
    xa /= np.linalg.norm(xa)
    ya = np.cross(-fwd, xa)                 # camera z = x cross y = -forward (MuJoCo looks along -z)
    return np.concatenate([xa, ya])


def nominal_pose():
    """(R_cam_to_world, origin) for the nominal camera."""
    xy = _xyaxes(POS, TARGET)
    x, y = xy[:3], xy[3:]
    z = np.cross(x, y)
    R = np.column_stack([x, y, z])
    return R, POS.copy()


def with_camera(spec_path):
    """Compile the evaluator model with the rack camera added. Adds a camera only, so physics is unchanged."""
    spec = mj.MjSpec.from_file(str(spec_path))
    spec.worldbody.add_camera(name=CAM_NAME, pos=POS.tolist(), xyaxes=_xyaxes(POS, TARGET).tolist(), fovy=FOVY)
    return spec.compile()


def perturb_scene(m, rng):
    """Evaluator only: set the physical camera pose to nominal plus a calibration error (+-2 mm, +-0.5 deg)."""
    cid = m.cam(CAM_NAME).id
    dpos = rng.uniform(-.002, .002, 3)
    drot = rng.uniform(-np.deg2rad(.5), np.deg2rad(.5), 3)
    R0, o = nominal_pose()
    from scipy.spatial.transform import Rotation
    R = Rotation.from_rotvec(drot).as_matrix() @ R0
    m.cam_pos[cid] = o + dpos
    q = Rotation.from_matrix(R).as_quat()          # x, y, z, w
    m.cam_quat[cid] = np.array([q[3], q[0], q[1], q[2]])   # MuJoCo wxyz
    return dict(dpos_m=dpos.round(5).tolist(), drot_deg=np.rad2deg(drot).round(3).tolist())


def backproject(depth, R, origin):
    """World points of every valid pixel, from the nominal intrinsics and pose. Returns (N, 3) and pixel index."""
    K = intrinsics(SHAPE)
    v, u = np.nonzero((depth > DEPTH_RANGE[0]) & (depth < DEPTH_RANGE[1]))
    z = depth[v, u].astype(float)
    p_cam = np.column_stack(((u - K[0, 2]) * z / K[0, 0], (K[1, 2] - v) * z / K[1, 1], -z))
    return p_cam @ R.T + origin, (v, u)


def estimate(depth, background, R=None, origin=None):
    """Pelvis x (rack frame) from one rack-camera frame, or None.

    background: empty-aisle depth captured at calibration. A robot pixel is closer than the background by at least
    BG_MARGIN_M. The estimate is the centre of the robot's x extent (3rd to 97th percentile) in the torso band.
    Returns dict(x=..., n=...) with x in world coordinates (the rack front is the plane x=0), or None.
    """
    if R is None:
        R, origin = nominal_pose()
    valid = (depth > DEPTH_RANGE[0]) & (depth < DEPTH_RANGE[1]) & (background > DEPTH_RANGE[0])
    near = valid & (depth < background - BG_MARGIN_M)
    if not near.any():
        return None
    P, (v, u) = backproject(np.where(near, depth, 0.), R, origin)
    sel = near[v, u]
    P = P[sel]
    band = (P[:, 2] > TORSO_Z[0]) & (P[:, 2] < TORSO_Z[1])
    P = P[band]
    if len(P) < MIN_POINTS:
        return dict(x=None, n=int(len(P)))
    lo, hi = np.percentile(P[:, 0], [3, 97])
    return dict(x=float(.5 * (lo + hi)), n=int(len(P)))


def background_depth(m, renderer, qpos0, away=20.):
    """Empty-aisle depth from the physical (perturbed) camera, captured with the robot moved far out of view."""
    d = mj.MjData(m)
    d.qpos[:] = qpos0
    d.qpos[0] = away
    mj.mj_forward(m, d)
    renderer.update_scene(d, camera=CAM_NAME)
    renderer.enable_depth_rendering()
    bg = renderer.render().copy()
    renderer.disable_depth_rendering()
    return bg.astype(np.float32)
