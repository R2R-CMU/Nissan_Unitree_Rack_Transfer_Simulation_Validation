"""Offline accuracy study for trimstack/dest_stance.py (NOTES 39bm, DEST_STANCE_NOTES.md). Development; diagnostic.

Sensor side (truth, used only to render and to score): the stocked plant model with the head camera, the destination
rack and the held part, plus the hypothetical destination tag board (start_tag.build_scene, render copy only).
Policy side (never sees truth): the estimator gets depth (and RGB for tags), encoders, IMU roll and pitch with
assumed error, pelvis height with assumed error, the in-hand estimate of the held part (truth plus a bounded error),
and the nominal rack CAD (plate and post geometry from the same model file, read as geometry only).

Usage (paths are arguments; nothing is hard-coded):
  dest_stance_study.py --root DIR --posture RESULT.json --store DIR --out FILE.jsonl --stand 0.0 --cells zero|grid|open
                       [--shard i/n] [--draws 10]
Writes one JSON line per cell and draw. Scratch and images go to --store only.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco as mj  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from trimstack import dest_stance as ds  # noqa: E402
from trimstack import start_tag as tagmod  # noqa: E402
from trimstack import navigation as nav  # noqa: E402
from trimstack.vision import intrinsics  # noqa: E402

PART_BODY = 'part_S15'
HAND_BODY = 'right_wrist_yaw_link'
PITCH_M = 0.141
GRID = dict(xy=(-.06, 0., .06), yaw=(-20., 0., 20.), tilt=(-4., 0., 4.))
IMU_SIG_DEG = 0.1
HEIGHT_SIG_M = ds.HEIGHT_SIGMA_M
INHAND_SIG_M = 0.0034          # 39bk in-hand budget, per axis (uniform +/- bound)
INHAND_SIG_DEG = 1.0
LAYOUT = 'dest_pair80'


def robot_and_rack_ids(m):
    """Robot geoms: bodies in the kinematic subtree of 'pelvis'. Rack and parts are excluded by construction."""
    pelvis = m.body('pelvis').id
    robot_bodies = set()
    for b in range(m.nbody):
        x = b
        while x != 0:
            if x == pelvis:
                robot_bodies.add(b)
                break
            x = m.body_parentid[x]
    robot = [g for g in range(m.ngeom) if m.geom_bodyid[g] in robot_bodies]
    held = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(PART_BODY).id]
    return np.array(robot, int), np.array(held, int)


def rack_plate_names(m):
    """Lattice CAD: divider plates and the top-row side cheeks (y), and the posts. Geometry names of the rack model."""
    names = []
    for g in range(m.ngeom):
        n = m.geom(g).name
        if n.startswith('target_divider') or n in ('target_cheek0_1', 'target_cheek0_-1'):
            names.append(n)
    posts = [m.geom(g).name for g in range(m.ngeom) if m.geom(g).name.startswith('target_post')]
    return names, posts


def quat_yaw_roll_pitch(q):
    x, y, z, w = q[1], q[2], q[3], q[0]
    r = Rotation.from_quat([x, y, z, w])
    roll, pitch, yaw = r.as_euler('xyz')
    return float(yaw), float(roll), float(pitch)


def make_truth_pose(post, dx, dy, dyaw_deg, droll_deg, dpitch_deg, stand):
    """Base pose: posture base plus offsets in world axes, minus the stand-off along world -x."""
    q = np.asarray(post[3:7], float)
    rot_d = (Rotation.from_euler('z', dyaw_deg, degrees=True) * Rotation.from_euler('y', dpitch_deg, degrees=True)
             * Rotation.from_euler('x', droll_deg, degrees=True))
    qr = rot_d * Rotation.from_quat([q[1], q[2], q[3], q[0]])
    qx = qr.as_quat()
    wxyz = np.array([qx[3], qx[0], qx[1], qx[2]])
    pos = np.array([post[0] + dx - stand, post[1] + dy, post[2]])
    return pos, wxyz


def set_sensor_pose(m, d, pos, wxyz, joints):
    d.qpos[:3] = pos
    d.qpos[3:7] = wxyz
    d.qpos[7:50] = joints
    mj.mj_forward(m, d)


def pose_T(pos, wxyz):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([wxyz[1], wxyz[2], wxyz[3], wxyz[0]]).as_matrix()
    T[:3, 3] = pos
    return T


def set_held_part(m, d, part_qadr, T_world_part):
    d.qpos[part_qadr:part_qadr + 3] = T_world_part[:3, 3]
    q = np.zeros(4)
    mj.mju_mat2Quat(q, T_world_part[:3, :3].ravel())
    d.qpos[part_qadr + 3:part_qadr + 7] = q


def part_world(m, d, part_qadr, body_id):
    xpos = np.asarray(d.xpos[body_id], float)
    R = np.asarray(d.xmat[body_id], float).reshape(3, 3)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xpos
    return T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', required=True)
    ap.add_argument('--posture', required=True)
    ap.add_argument('--store', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--stand', type=float, default=0.0)
    ap.add_argument('--cells', choices=['zero', 'grid', 'grid0', 'open'], default='zero')
    ap.add_argument('--draws', type=int, default=10)
    ap.add_argument('--shard', default='0/1')
    ap.add_argument('--noise', action='store_true', help='apply sensor noise (grid runs)')
    ap.add_argument('--x-bias', type=float, default=0.0, help='calibrated plane-distance offset (m), from the zero-noise check')
    ap.add_argument('--estimators', default='depth_seed0,depth_sweep,tags,both', help='comma list of estimator names to run')
    args = ap.parse_args()
    root = Path(args.root)
    store = Path(args.store)
    si, sn = [int(v) for v in args.shard.split('/')]

    res = json.load(open(args.posture))
    pb = res['reestimate']['posture_evaluation_only']
    post = np.asarray(pb['qpos_0_49'], float)
    row = min(res['rack_log'], key=lambda r: abs(r['t'] - pb['t_s']))
    part_T_log = pose_T(np.array(row['part_pos_mm'], float) / 1000., np.array(row['part_quat'], float))

    # sensor side: variant copy with the hypothetical destination board (render only)
    variant = store / 'sensor_variant'
    if not variant.exists():
        tagmod.build_scene(root, variant, LAYOUT)
    sensor = mj.MjModel.from_xml_path(str(variant / 'g1_free.xml'))
    sd = mj.MjData(sensor)
    policy_model = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    robot, held = robot_and_rack_ids(policy_model)
    plates, posts = rack_plate_names(policy_model)
    cad = ds.rack_cad(policy_model, plates, posts, front_x=0.)
    pol = ds.make_policy(root / 'g1_free.xml', 'g1_head_rgb', HAND_BODY, PART_BODY, robot, held)
    qadr_sensor = int(sensor.jnt_qposadr[sensor.body_jntadr[sensor.body(PART_BODY).id]])
    qadr_pol = pol.held_qadr
    body_part = sensor.body(PART_BODY).id
    calibration = dict(nominal_range_m=0.50 + args.stand, yaw_sign=+1., x_bias_m=args.x_bias)   # commanded stand, not truth
    intr = intrinsics((270, 480))
    rgb_r = mj.Renderer(sensor, height=tagmod.RGB_HW[0], width=tagmod.RGB_HW[1], max_geom=8000)
    dep_r = mj.Renderer(sensor, height=270, width=480, max_geom=8000)

    # cells
    cells = []
    if args.cells == 'zero':
        for dx in GRID['xy']:
            for dy in GRID['xy']:
                for dyaw in GRID['yaw']:
                    cells.append(dict(dx=dx, dy=dy, dyaw=dyaw, droll=0., dpitch=0., k=0))
    elif args.cells == 'grid':
        import itertools
        for dx, dy, dyaw, dp, dr in itertools.product(GRID['xy'], GRID['xy'], GRID['yaw'], GRID['tilt'], GRID['tilt']):
            cells.append(dict(dx=dx, dy=dy, dyaw=dyaw, droll=dr, dpitch=dp, k=0))
    elif args.cells == 'grid0':      # amendment 3: 3-D grid at tilt zero (stand-offs)
        import itertools
        for dx, dy, dyaw in itertools.product(GRID['xy'], GRID['xy'], GRID['yaw']):
            cells.append(dict(dx=dx, dy=dy, dyaw=dyaw, droll=0., dpitch=0., k=0))
    else:
        for k in range(6):
            cells.append(dict(dx=0., dy=0., dyaw=0., droll=0., dpitch=0., k=k))
    cells = [(gi, c) for gi, c in enumerate(cells)][si::sn]   # global cell index keeps noise draws distinct per shard
    if args.cells == 'zero':
        args.draws = 1          # no noise: one draw per cell is the full answer

    out = open(args.out, 'w')
    rng_master = np.random.default_rng(20261221)
    for ci, c in cells:
        pos0, q0 = make_truth_pose(post, c['dx'], c['dy'], c['dyaw'], c['droll'], c['dpitch'], args.stand)
        pos0 = pos0.copy()
        pos0[1] -= c['k'] * PITCH_M
        # held part: the logged world pose at the posture base, carried rigidly with the base (translation and
        # rotation) to the new base pose. Scoring and rendering only.
        T_base_post = pose_T(post[:3], post[3:7])
        T_base_new = pose_T(pos0, q0)
        T_part_world = T_base_new @ np.linalg.inv(T_base_post) @ part_T_log
        for draw in range(args.draws):
            rng = np.random.default_rng([ci, draw, 0x39B3])
            # per-draw sensor error (extrinsic), per-draw IMU, height and in-hand estimate errors
            if args.noise:
                saved = (sensor.cam_quat.copy(), sensor.cam_pos.copy())
                nav._head_extrinsic(sensor, int(rng.integers(1 << 30)))
            set_sensor_pose(sensor, sd, pos0, q0, post[7:50])
            set_held_part(sensor, sd, qadr_sensor, T_part_world)
            mj.mj_forward(sensor, sd)
            dep_r.update_scene(sd, camera='g1_head_rgb')
            dep_r.enable_depth_rendering()
            depth_clean = dep_r.render().copy()
            dep_r.disable_depth_rendering()
            rgb_r.update_scene(sd, camera='g1_head_rgb')
            rgb_clean = rgb_r.render().copy()
            if args.noise:
                sensor.cam_quat[:] = saved[0]
                sensor.cam_pos[:] = saved[1]
            # policy-side inputs (pose errors drawn per draw, not truth)
            _, roll_t, pitch_t = quat_yaw_roll_pitch(q0)
            imu = np.radians(rng.normal(0., IMU_SIG_DEG, 2)) if args.noise else np.zeros(2)
            h_err = rng.normal(0., HEIGHT_SIG_M) if args.noise else 0.
            ih = np.zeros(6)
            if args.noise:
                ih[:3] = rng.uniform(-INHAND_SIG_M, INHAND_SIG_M, 3)
                ih[3:] = np.radians(rng.uniform(-INHAND_SIG_DEG, INHAND_SIG_DEG, 3))
            T_wrist = np.eye(4)
            sd_body = sd.body(HAND_BODY)
            T_wrist[:3, :3] = np.asarray(sd_body.xmat, float).reshape(3, 3)
            T_wrist[:3, 3] = np.asarray(sd_body.xpos, float)
            T_true_part = np.linalg.inv(T_wrist) @ T_part_world
            Rerr = Rotation.from_rotvec(ih[3:]).as_matrix()
            T_est_part = T_true_part.copy()
            T_est_part[:3, :3] = Rerr @ T_true_part[:3, :3]
            T_est_part[:3, 3] = T_true_part[:3, 3] + ih[:3]
            frames = []
            # the policy's attitude and height estimates
            r_est = roll_t + imu[0]
            p_est = pitch_t + imu[1]
            h_est = float(sd.qpos[2]) + h_err
            for fi in range(3):
                frng = np.random.default_rng([ci, draw, fi, 0x51])
                depth = depth_clean
                if args.noise:
                    depth = nav._sensor_depth(depth_clean, frng, intr[0, 0])
                rgb = tagmod.simulate_image_noise(rgb_clean, frng) if args.noise else rgb_clean
                frames.append(ds.Frame(depth=depth, joints=np.asarray(post[7:50], float), height_m=h_est,
                                       roll_rad=r_est, pitch_rad=p_est, rgb=rgb, hand_T_part=T_est_part))
            # estimators: depth-as-is, depth with seed sweep, tags, both (per-frame and fused)
            rec = dict(cell=c, draw=draw, truth=dict(x=float(pos0[0]), y=float(pos0[1]),
                                                     yaw=float(quat_yaw_roll_pitch(q0)[0])),
                       stand=args.stand)
            wanted = set(args.estimators.split(','))
            for name, kw in [('depth_seed0', dict(mode='depth', seeds=ds.SEEDS_ONE)),
                             ('depth_sweep', dict(mode='depth', seeds=ds.SEEDS)),
                             ('tags', dict(mode='tags', tag_layout=LAYOUT, seeds=ds.SEEDS_ONE)),
                             ('both', dict(mode='both', tag_layout=LAYOUT, seeds=ds.SEEDS))]:
                if name not in wanted:
                    continue
                e = ds.estimate(frames, policy=pol, cad=cad, calibration=calibration, **kw)
                rec[name] = dict(ok=e['ok'], reason=e['reason'],
                                 x=e['x_m'], y=e['y_m'], yaw=e['yaw_rad'], source=e['source'],
                                 frames=[dict(ok=f['ok'], reason=f['reason'], x=f.get('x'), y=f.get('y'),
                                              yaw=f.get('yaw')) for f in e['frames']])
            out.write(json.dumps(rec, default=float) + '\n')
            out.flush()
        print('cell', ci, c, flush=True)
    out.close()


if __name__ == '__main__':
    main()
