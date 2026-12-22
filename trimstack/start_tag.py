"""Opt-in start-check AprilTag path (--start-tag, off by default).

Nominal design data (policy constants, rack frame = world frame of the release):
the source rack front plane is x = 0 with its normal toward the aisle (-x). The tags sit flush on the
source base panel (front face x = 0, y 0.174..1.026, z 0.400..0.514 m). Tags are on the rack only, never on
a part, and carry no collision (contype 0, conaffinity 0). The nominal board is the only tag geometry the
policy knows. The simulator builds the scene and draws a per-seed placement offset that the policy never sees.

Policy side: AprilTag 36h11 detection (trimstack.handeye, cv2.aruco) and PnP on the head RGB image, with the
camera pose from the pelvis-frame kinematics the depth path already uses. Simulator side: scene variant,
placement offset, and image noise (dedicated rng streams).
"""
from pathlib import Path
import os
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from . import handeye

LAYOUT = 'pair160'            # chosen on feasibility data only (trimstack/start_tag feasibility, dev seeds 10-21)
RGB_ROT = 3                   # texture quarter turns, verified against the render (plate axes, detected corner order)
PLANE_X = -0.0005             # 0.5 mm proud of the base front face (flush, so the depth fit sees the same plane)
BOARD_Z = .25                 # board centre height: under the source base, in the head camera's lower view
PLANE_Y = .60                 # single-tag centre y (centre of the source base front)
QUIET = 10. / 8.              # printed plate = marker side x 10/8 (one white cell each side around the 8-cell marker)
MJCF_FILES = ('g1_free.xml', 'approach.xml')
RGB_HW = (540, 960)           # head RGB stream (2x the depth raster, so a 80 mm tag spans ~34 px at 1.41 m)
IMG_NOISE_GREY = 10.          # grey levels of image noise (simulator side), as handeye_sim.SIGMA_IMG
PLACE_SIGMA_M = .002          # nominal-versus-actual placement offset, per axis (simulator side, hidden from policy)
PLACE_SIGMA_RAD = np.radians(.5)

# Layouts: (tag id, tag centre y) pairs on one board, tag side length (black marker edge), board centre z.
LAYOUTS = {
    'one80': dict(tags=[(0, PLANE_Y)], side=.080, z=BOARD_Z),
    'pair80': dict(tags=[(0, .45), (1, .80)], side=.080, z=BOARD_Z),
    'pair120': dict(tags=[(0, .45), (1, .80)], side=.120, z=BOARD_Z),
    'pair160': dict(tags=[(0, .45), (1, .80)], side=.160, z=BOARD_Z),
    # 39bm study only (hypothetical destination board, render model only; no such tag exists in the committed scene):
    # two 80 mm tags on the header front (rack front plane x = 0, header z 1.31 to 1.40 m).
    'dest_pair80': dict(tags=[(2, -.27), (3, -.50)], side=.080, z=1.355, plane_x=0.),
}
# Corner order of the canonical marker (TL, TR, BR, BL) in the tag frame: x right, y up, z out of the face.
TAG_CORNERS = np.array([[-.5, .5, 0.], [.5, .5, 0.], [.5, -.5, 0.], [-.5, -.5, 0.]])
# World board frame: x_b = -y (robot's right), y_b = +z (up), z_b = -x (out of the face, toward the aisle).
R_BOARD = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])


def board_origin(layout):
    ys = [y for _, y in LAYOUTS[layout]['tags']]
    return np.array([LAYOUTS[layout].get('plane_x', PLANE_X), float(np.mean(ys)), LAYOUTS[layout]['z']])


def tag_centres(layout):
    """Nominal world centre of each tag on the layout."""
    o = board_origin(layout)
    px = LAYOUTS[layout].get('plane_x', PLANE_X)
    return {tid: np.array([px, y, LAYOUTS[layout]['z']]) for tid, y in LAYOUTS[layout]['tags']}


def board_object_points(layout):
    """Board-frame object points (4x3) for each tag id, board frame origin at board_origin."""
    o = board_origin(layout)
    side = LAYOUTS[layout]['side']
    out = {}
    for tid, c in tag_centres(layout).items():
        local = c - o                        # offset in world axes
        off_b = R_BOARD.T @ local            # same offset in the board frame
        out[tid] = (TAG_CORNERS * side) + off_b
    return out


def world_board_T(layout):
    T = np.eye(4)
    T[:3, :3] = R_BOARD
    T[:3, 3] = board_origin(layout)
    return T


def _inv(T):
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def estimate_body_pose(rgb, K, cam_xmat, cam_xpos, layout, detector=None):
    """Pelvis-frame pose of the rack board from one head RGB image.

    cam_xmat, cam_xpos: MuJoCo camera pose in the pelvis frame (the depth path's view). Returns
    (T_world_pelvis 4x4, n_tags, rms_px) or None. Only detection of the layout's tag IDs is used.
    """
    gray = rgb if rgb.ndim == 2 else cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    det = detector or handeye._detector()
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return None
    objs = board_object_points(layout)
    obj_pts, img_pts, n = [], [], 0
    for c, tid in zip(corners, ids.ravel()):
        if int(tid) in objs:
            obj_pts.append(objs[int(tid)])
            img_pts.append(c.reshape(4, 2))
            n += 1
    if n == 0:
        return None
    obj = np.vstack(obj_pts).astype(np.float64)
    img = np.vstack(img_pts).astype(np.float64)
    if n == 1:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    else:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, None, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    T_cam_board = np.eye(4)
    T_cam_board[:3, :3] = cv2.Rodrigues(rvec)[0]
    T_cam_board[:3, 3] = tvec.ravel()
    # MuJoCo camera axes (x right, y up, -z forward) to OpenCV (x right, y down, z forward).
    T_pelvis_cam = np.eye(4)
    T_pelvis_cam[:3, :3] = np.asarray(cam_xmat, float).reshape(3, 3) @ np.diag([1., -1., -1.])
    T_pelvis_cam[:3, 3] = np.asarray(cam_xpos, float)
    T_pelvis_board = T_pelvis_cam @ T_cam_board
    T_world_pelvis = world_board_T(layout) @ _inv(T_pelvis_board)
    return T_world_pelvis, n, rms


def pose_xy_yaw(T):
    """x, y and yaw (rad) of a pelvis pose matrix."""
    return float(T[0, 3]), float(T[1, 3]), float(np.arctan2(T[1, 0], T[0, 0]))


# ---- simulator side -------------------------------------------------------

def _png(path, tag_id, side_px, rot):
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), tag_id,
                                           side_px)
    # Plate = marker frame (8 cells: one black border cell plus the 6x6 code) with one white quiet-zone cell each side.
    cell = side_px / 8.
    pad = int(round(cell))
    img = cv2.copyMakeBorder(marker, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    # rot: quarter turns applied to the texture so the marker's canonical top-left corner shows at the physical top-left
    # as the head camera sees it (verified in the feasibility renders: rot=3 matches the plate axes below).
    cv2.imwrite(str(path), np.rot90(img, rot).copy())


def build_scene(root, out, layout, rot=3):
    """Scene variant: every release entry linked, the two MJCF files patched with the layout's tag plates.
    Textures are written into out. Returns the variant directory (the release root is not modified)."""
    root, out = Path(root).resolve(), Path(out)
    out.mkdir(parents=True, exist_ok=False)
    for entry in root.iterdir():
        if entry.name in MJCF_FILES or entry.name.startswith('.'):
            continue
        os.symlink(entry, out / entry.name)
    side = LAYOUTS[layout]['side']
    half_plane = side * QUIET / 2.
    # Plate frame: local x = world +z, local y = world +y, local z = world -x (normal toward the aisle).
    quat = '0.70710678 0 -0.70710678 0'
    for tid, c in tag_centres(layout).items():
        _png(out / f'tag{tid}.png', tid, 600, rot)
    for name in MJCF_FILES:
        tree = ET.fromstring((root / name).read_text())
        asset = tree.find('asset')
        world = tree.find('worldbody')
        for tid, c in tag_centres(layout).items():
            ET.SubElement(asset, 'texture', name=f'tag{tid}_tex', type='2d', file=f'tag{tid}.png')
            ET.SubElement(asset, 'material', name=f'tag{tid}_mat', texture=f'tag{tid}_tex', specular='0', shininess='0',
                          reflectance='0')
            # Normal-plane plate: a plane needs an explicit half extent (size) and its centre.
            world.append(ET.Element('geom', name=f'start_tag{tid}', type='plane',
                                    pos=' '.join(f'{v:.6f}' for v in c), quat=quat,
                                    size=f'{half_plane:.6f} {half_plane:.6f} 0.001', material=f'tag{tid}_mat',
                                    contype='0', conaffinity='0', group='0'))
        (out / name).write_text(ET.tostring(tree, encoding='unicode'))
    return out


def draw_placement_offset(seed):
    """Per-seed nominal-versus-actual board offset (simulator side): (R_off 3x3, t_off 3) on the board origin."""
    rng = np.random.default_rng([seed, 0x7A6])
    t = rng.normal(0., PLACE_SIGMA_M, 3)
    a = rng.normal(0., PLACE_SIGMA_RAD, 3)
    R = cv2.Rodrigues(a.reshape(3, 1))[0]
    return R, t


def apply_placement_offset(m, layout, R_off, t_off):
    """Moves the plate geoms of a MuJoCo model by a rigid offset about the board origin (simulator side only)."""
    import mujoco as mj
    o = board_origin(layout)
    for tid, c in tag_centres(layout).items():
        gid = m.geom(f'start_tag{tid}').id
        p = m.geom_pos[gid].copy()
        new_p = R_off @ (p - o) + o + t_off
        q_off = np.zeros(4)
        mj.mju_mat2Quat(q_off, R_off.ravel())
        q = np.zeros(4)
        mj.mju_mulQuat(q, q_off, m.geom_quat[gid].copy())
        m.geom_pos[gid] = new_p
        m.geom_quat[gid] = q
    return m


def simulate_image_noise(rgb, rng):
    """Image noise on the RGB stream (simulator side)."""
    noisy = rgb.astype(np.float64) + rng.normal(0., IMG_NOISE_GREY, rgb.shape)
    return np.clip(noisy, 0, 255).astype(np.uint8)
