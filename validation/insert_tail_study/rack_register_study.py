"""Offline accuracy study for trimstack/rack_register.py (NOTES 39bn). Development; diagnostic.

Sensor side (truth, used only to render and to score): the stocked plant model; the destination rack is rendered
from the model; the held part at its logged pose carried with the base; sensor noise, extrinsic error, IMU and
height errors, in-hand error and an optional as-built rack displacement are applied here only.
Policy side (never sees truth): the estimator gets depth, encoders, IMU roll and pitch (noisy), pelvis height
(noisy), the in-hand estimate, the rack boxes built from the nominal CAD (geometry only), the robot XML and the
commanded stand-off.

Usage (paths are arguments; nothing is hard-coded):
  rack_register_study.py --root DIR --postures P1.json,P2.json,P3.json --store DIR --out FILE.jsonl
        --design {design31,zero,openings,asbuilt,ablation,frames} --stand 0.0 [--draws 10] [--shard i/n]
        [--sources depth,ext_rot,ext_trans,imu,inhand,rack] [--frames 3] [--cells-only even|odd]
Writes one JSON line per cell and draw. Scratch and images go to --store only.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco as mj  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from trimstack import rack_register as rr  # noqa: E402
from trimstack import navigation as nav  # noqa: E402
from trimstack.vision import intrinsics  # noqa: E402
from validation.insert_tail_study import dest_stance_study as dss  # noqa: E402

PITCH_M = 0.141
PART_BODY = dss.PART_BODY
HAND_BODY = dss.HAND_BODY
IMU_SIG = np.radians(0.1)
HEIGHT_SIG_M = 0.002
INHAND_M = 0.0034
INHAND_RAD = np.radians(1.0)
ASBUILT_M = 0.002
ROT_DEG = 0.5
TRANS_M = 0.003
TAG = 0x39B0
# opening lateral centres relative to the P1 opening (D01, the posture's end column): tall rows k = 0..5 at
# -k * pitch; short rows have two columns at -0.1525 and -0.5525 m (cheek-bounded, each repeated in 3 rows)
OPENINGS = dict(tall=[-k * PITCH_M for k in range(6)], short=[-0.1525, -0.5525])


def design31():
    cells = []
    for dx in (-.06, 0., .06):
        for dy in (-.06, 0., .06):
            for dyaw in (-20., 0., 20.):
                cells.append(dict(dx=dx, dy=dy, dyaw=dyaw, droll=0., dpitch=0.))
    for dr in (-4., 4.):
        for dp in (-4., 4.):
            cells.append(dict(dx=0., dy=0., dyaw=0., droll=dr, dpitch=dp))
    return cells


def rack_boxes(model):
    """Rack boxes from the nominal CAD: centre and half size of each box geom of the destination rack body."""
    d = mj.MjData(model)
    mj.mj_forward(model, d)
    C, H = [], []
    for g in range(model.ngeom):
        if model.geom(g).name.startswith('target') and model.geom_type[g] == mj.mjtGeom.mjGEOM_BOX:
            C.append(np.array(d.geom_xpos[g], float))
            H.append(np.array(model.geom_size[g], float))
    return rr.Rack(centres=np.array(C), halves=np.array(H))


def apply_extrinsic(sensor, rng, rot_on, trans_on):
    """Head camera extrinsic error on the sensor copy (rotation about camera axes, translation); returns restore."""
    saved = (sensor.cam_quat.copy(), sensor.cam_pos.copy())
    cid = sensor.camera('g1_head_rgb').id
    rot = np.radians(rng.uniform(-ROT_DEG, ROT_DEG, 3)) if rot_on else np.zeros(3)
    trans = rng.uniform(-TRANS_M, TRANS_M, 3) if trans_on else np.zeros(3)
    qe = np.array([1., 0., 0., 0.])
    for axis, ang in zip(np.eye(3), rot):
        q = np.zeros(4)
        mj.mju_axisAngle2Quat(q, axis, ang)
        tmp = np.zeros(4)
        mj.mju_mulQuat(tmp, qe, q)
        qe = tmp
    quat = np.zeros(4)
    mj.mju_mulQuat(quat, sensor.cam_quat[cid].copy(), qe)
    sensor.cam_quat[cid] = quat
    sensor.cam_pos[cid] = sensor.cam_pos[cid] + trans

    def restore():
        sensor.cam_quat[:] = saved[0]
        sensor.cam_pos[:] = saved[1]
    return restore


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', required=True)
    ap.add_argument('--postures', required=True)
    ap.add_argument('--store', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--design', choices=['design31', 'zero', 'openings', 'asbuilt', 'ablation', 'frames'], required=True)
    ap.add_argument('--stand', type=float, default=0.0)
    ap.add_argument('--draws', type=int, default=10)
    ap.add_argument('--shard', default='0/1')
    ap.add_argument('--sources', default='depth,ext_rot,ext_trans,imu,inhand,rack')
    ap.add_argument('--frames', type=int, default=3)
    ap.add_argument('--draw-start', type=int, default=0)
    ap.add_argument('--only-cell', type=int, default=-1, help='run only this design cell index (test postures)')
    ap.add_argument('--dy-shift', type=float, default=0.0, help='lateral base shift (m) added to each cell (openings)')
    ap.add_argument('--cells-only', choices=['even', 'odd', 'all'], default='all')
    ap.add_argument('--dump', default='', help='npz of the frames of one job (cell:draw) with a separate truth block')
    ap.add_argument('--dump-cell', default='', help='cell index:draw to dump, e.g. 18:0')
    args = ap.parse_args()
    root = Path(args.root)
    store = Path(args.store)
    si, sn = [int(v) for v in args.shard.split('/')]
    src = set(args.sources.split(','))
    postures = []
    for i, p in enumerate(args.postures.split(',')):
        res = json.load(open(p))
        pb = res['reestimate']['posture_evaluation_only']
        row = min(res['rack_log'], key=lambda r: abs(r['t'] - pb['t_s']))
        postures.append(dict(idx=i, name=Path(p).stem, post=np.asarray(pb['qpos_0_49'], float),
                             part_T=dss.pose_T(np.array(row['part_pos_mm'], float) / 1000., np.array(row['part_quat'], float))))

    policy_model = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    rack = rack_boxes(policy_model)
    robot = rr.Robot(xml_path=str(root / 'g1_free.xml'), camera='g1_head_rgb', hand_body=HAND_BODY, held_body=PART_BODY)
    sensor = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    sd = mj.MjData(sensor)
    nominal_geom_pos = sensor.geom_pos.copy()
    rack_ids = [g for g in range(sensor.ngeom) if sensor.geom(g).name.startswith('target')]
    qadr_sensor = int(sensor.jnt_qposadr[sensor.body_jntadr[sensor.body(PART_BODY).id]])
    body_part = sensor.body(PART_BODY).id
    dep_r = mj.Renderer(sensor, height=270, width=480, max_geom=8000)
    intr = intrinsics((270, 480))
    f_px = intr[0, 0]

    # cell list
    if args.design == 'design31':
        cells = [(i, c, 0) for i, c in enumerate(design31())]
    elif args.design == 'zero':
        cells = [(i, c, 0) for i, c in enumerate(design31()[:27])]
    elif args.design == 'asbuilt':
        cells = [(i, c, 0) for i, c in enumerate(design31())]
    elif args.design == 'ablation':
        base = [c for c in design31()[:27] if c['droll'] == 0. and c['dpitch'] == 0.]
        sel = [c for c in base if (c['dx'], c['dy'], c['dyaw']) in
               [(-.06, -.06, -20.), (-.06, .06, -20.), (.06, -.06, 20.), (.06, .06, 20.), (0., 0., 0.),
                (-.06, -.06, 20.), (.06, .06, -20.), (-.06, .06, 20.), (.06, -.06, -20.)]]
        cells = [(i, c, 0) for i, c in enumerate(sel)]
    elif args.design == 'frames':
        cells = [(i, c, 0) for i, c in enumerate(design31()[:27])
                 if (c['dx'], c['dy'], c['dyaw']) in [(-.06, -.06, -20.), (.06, .06, 20.), (0., 0., 0.)]]
    elif args.design == 'openings':
        cells = []
    cells = [c for c in cells if (args.cells_only == 'all' or (args.cells_only == 'even') == (c[0] % 2 == 0))]
    if args.only_cell >= 0:
        cells = [c for c in cells if c[0] == args.only_cell]
    cells = cells[si::sn]

    job = []
    for pst in postures:
        if args.design == 'openings':
            for k, dyo in enumerate(OPENINGS['tall']):
                job.append((pst, dict(dx=0., dy=dyo, dyaw=0., droll=0., dpitch=0.), 100 + k, 'tall%d' % k))
            for j, dyo in enumerate(OPENINGS['short']):
                job.append((pst, dict(dx=0., dy=dyo, dyaw=0., droll=0., dpitch=0.), 200 + j, 'short%d' % j))
        else:
            for ci, c, _ in cells:
                job.append((pst, dict(c, dy=c['dy'] + args.dy_shift), ci, None))

    out = open(args.out, 'w')
    for pst, c, ci, tag in job:
        post = pst['post']
        pos0, q0 = dss.make_truth_pose(post, c['dx'], c['dy'], c['dyaw'], c['droll'], c['dpitch'], args.stand)
        pos0 = pos0.copy()
        T_base_post = dss.pose_T(post[:3], post[3:7])
        T_base_new = dss.pose_T(pos0, q0)
        T_part_world = T_base_new @ np.linalg.inv(T_base_post) @ pst['part_T']
        draws = args.draws
        for draw in range(args.draw_start, args.draw_start + draws):
            gid = [pst['idx'], int(round(args.stand * 1000)), ci, draw, TAG]
            rng = np.random.default_rng(gid)
            restore = apply_extrinsic(sensor, rng, 'ext_rot' in src, 'ext_trans' in src) if ('ext_rot' in src or 'ext_trans' in src) else None
            if 'rack' in src:
                sensor.geom_pos[:] = nominal_geom_pos
                for g in rack_ids:
                    sensor.geom_pos[g] = nominal_geom_pos[g] + rng.uniform(-ASBUILT_M, ASBUILT_M, 3)
            dss.set_sensor_pose(sensor, sd, pos0, q0, post[7:50])
            dss.set_held_part(sensor, sd, qadr_sensor, T_part_world)
            mj.mj_forward(sensor, sd)
            dep_r.update_scene(sd, camera='g1_head_rgb')
            dep_r.enable_depth_rendering()
            clean = dep_r.render().copy()
            dep_r.disable_depth_rendering()
            if restore is not None:
                restore()
            if 'rack' in src:
                sensor.geom_pos[:] = nominal_geom_pos
            _, roll_t, pitch_t = dss.quat_yaw_roll_pitch(q0)
            imu = rng.normal(0., IMU_SIG, 2) if 'imu' in src else np.zeros(2)
            h_est = float(post[2]) + (rng.normal(0., HEIGHT_SIG_M) if 'imu' in src else 0.)
            ih = np.zeros(6)
            if 'inhand' in src:
                ih[:3] = rng.uniform(-INHAND_M, INHAND_M, 3)
                ih[3:] = rng.uniform(-INHAND_RAD, INHAND_RAD, 3)
            T_wrist = np.eye(4)
            sb = sd.body(HAND_BODY)
            T_wrist[:3, :3] = np.array(sb.xmat).reshape(3, 3)
            T_wrist[:3, 3] = np.array(sb.xpos)
            T_true = np.linalg.inv(T_wrist) @ T_part_world
            T_est = T_true.copy()
            T_est[:3, :3] = Rotation.from_rotvec(ih[3:]).as_matrix() @ T_true[:3, :3]
            T_est[:3, 3] = T_true[:3, 3] + ih[:3]
            frames = []
            for fi in range(args.frames):
                frng = np.random.default_rng(gid + [fi, 0x51])
                depth = nav._sensor_depth(clean, frng, f_px) if 'depth' in src else clean
                frames.append(rr.Frame(depth=depth, joints=np.asarray(post[7:50], float), height_m=h_est,
                                       roll_rad=roll_t + imu[0], pitch_rad=pitch_t + imu[1], hand_T_part=T_est))
            if args.dump and args.dump_cell == '%d:%d' % (ci, draw) and tag is None:
                np.savez(args.dump, depth=np.stack([f.depth for f in frames]), joints=np.asarray(post[7:50], float),
                         heights=np.array([f.height_m for f in frames]), rolls=np.array([f.roll_rad for f in frames]),
                         pitches=np.array([f.pitch_rad for f in frames]), hand_T_part=T_est, stand=args.stand)
                json.dump(dict(truth=dict(x=float(pos0[0]), y=float(pos0[1]), yaw=float(dss.quat_yaw_roll_pitch(q0)[0]))),
                          open(args.dump + '.truth.json', 'w'))
            t0 = time.perf_counter()
            est = rr.register_base(frames, rack, robot, args.stand)
            dt = time.perf_counter() - t0
            tx, ty = float(pos0[0]), float(pos0[1])
            tyaw = float(dss.quat_yaw_roll_pitch(q0)[0])
            rec = dict(posture=pst['name'], design=args.design, stand=args.stand, cell=ci, cell_params=c, opening=tag,
                       draw=draw, sources=sorted(src), frames=args.frames, truth=dict(x=tx, y=ty, yaw=tyaw),
                       ok=est['ok'], reason=est['reason'], time_s=dt, alias=est['alias'], best=est['best'],
                       frame_reasons=[f.get('reason') for f in est['frames']], frame_recs=est['frames'],
                       modes=est['modes'])
            if est['ok']:
                ex = (est['x_m'] - tx) * 1000.
                ey = (est['y_m'] - ty) * 1000.
                eyaw = float(np.degrees(np.arctan2(np.sin(est['yaw_rad'] - tyaw), np.cos(est['yaw_rad'] - tyaw))))
                rec.update(est=dict(x=est['x_m'], y=est['y_m'], yaw=est['yaw_rad'], sigma=est['sigma']),
                           ex_mm=ex, ey_mm=ey, eyaw_deg=eyaw, e_part_mm=ey + 500. * np.radians(eyaw))
            out.write(json.dumps(rec, default=float) + '\n')
            out.flush()
        print('cell', ci, tag, c, flush=True)
    out.close()


if __name__ == '__main__':
    main()
