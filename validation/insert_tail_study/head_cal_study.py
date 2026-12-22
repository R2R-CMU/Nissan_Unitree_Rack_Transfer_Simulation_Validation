"""Calibrated accuracy study for trimstack/rack_register.py with the head-camera calibration (NOTES 39bp tasks B3 and C).
Development; offline; rendering only. Truth is used only to render and to score (labelled 'truth').

Modes:
  calibrate  --shifts 0-49 --out STORE          one calibration per mounting shift (sensor side and fit), writes
                                                cal_<shift>.json (policy-visible record) and cal_<shift>_eval.json
                                                (evaluator only: truth error, attempts, time).
  study      --split dev|test|open --out F.jsonl [--shard i/n]
                                                renders the frames of each job and runs the control (nominal
                                                extrinsic) and the calibrated estimator on the same frames.

Sensor side (truth): the stocked plant copy with the shift's mounting draw (head_calibration.draw_mount) and the
rack CAD; sensor noise (navigation._sensor_depth), IMU and pelvis-height errors, in-hand error. Policy side: the
estimator only (depth, encoders, IMU, pelvis height, in-hand estimate, rack boxes from the nominal CAD, the robot
XML, the commanded stand-off, the commanded lateral origin and, for the calibrated arm, the calibration record).

Usage: TRIM_ROOT=... MUJOCO_GL=egl python -B head_cal_study.py MODE ...  (repo root on PYTHONPATH or implied)
"""
import argparse
import json
import os
import sys
import time
import zlib
from pathlib import Path

import numpy as np

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco as mj  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from trimstack import rack_register as rr  # noqa: E402
from trimstack import navigation as nav  # noqa: E402
from trimstack import head_calibration as hc  # noqa: E402
from trimstack.vision import intrinsics  # noqa: E402
from validation.insert_tail_study import dest_stance_study as dss  # noqa: E402
from validation.insert_tail_study import rack_register_study as rs  # noqa: E402

# Posture result files are passed by argument (--postures P1=PATH,P2=PATH,P3=PATH); no store paths are kept in code.
POSTURES = {}
STUDY_TAG = 0xB1          # 39bp: fresh streams for every draw (the 39bn streams are not reused)
STANDS = (0.0, 0.075, 0.10, 0.15, 0.20)
Y_CMD_P1 = -0.020
IMU_SIG = np.radians(0.1)
HEIGHT_SIG_M = 0.002
INHAND_M = 0.0034
INHAND_RAD = np.radians(1.0)
FRAMES = 3
# ASSUMED magnitudes (39bp amendment 3): joint encoder zero offset per shift (all 43 joints, waist included) and
# reading noise per frame. Not measured. The estimator receives these readings, never the true joints.
ENC_ZERO_DEG = 0.2
ENC_NOISE_DEG = 0.05


def design_b():
    """39bp design: 27 cells at dx, dy in {-60, 0, +60} mm is replaced by dy in {-40, 0, +40} mm (odometry bound),
    yaw in {-20, 0, +20} deg, plus the four roll and pitch corners (+/-4 deg) at the centre. Index 13 is the centre."""
    cells = []
    for dx in (-.06, 0., .06):
        for dy in (-.04, 0., .04):
            for dyaw in (-20., 0., 20.):
                cells.append(dict(dx=dx, dy=dy, dyaw=dyaw, droll=0., dpitch=0.))
    for dr in (-4., 4.):
        for dp in (-4., 4.):
            cells.append(dict(dx=0., dy=0., dyaw=0., droll=dr, dpitch=dp))
    return cells


def load_posture(path):
    res = json.load(open(path))
    pb = res['reestimate']['posture_evaluation_only']
    row = min(res['rack_log'], key=lambda r: abs(r['t'] - pb['t_s']))
    post = np.asarray(pb['qpos_0_49'], float)
    part_T = dss.pose_T(np.array(row['part_pos_mm'], float) / 1000., np.array(row['part_quat'], float))
    return post, part_T


def jobs_for(split):
    """Job list (dicts) for a split. Shifts: dev 0-24, test 25-49 (39bp; disjoint). Openings use dev shifts 0-24."""
    cells = design_b()
    jobs = []
    if split == 'dev':
        even = [i for i in range(len(cells)) if i % 2 == 0]
        for rank, ci in enumerate(even):
            for s in STANDS:
                for d in range(5):
                    jobs.append(dict(split=split, posture='P1', stand=s, cell=ci, dy_shift=0., draw=d,
                                     shift=5 * (rank % 5) + d, opening=None))
    elif split == 'test':
        odd = [i for i in range(len(cells)) if i % 2 == 1]
        for rank, ci in enumerate(odd):
            for s in STANDS:
                for d in range(10):
                    jobs.append(dict(split=split, posture='P1', stand=s, cell=ci, dy_shift=0., draw=d,
                                     shift=25 + 5 * (rank % 5) + d % 5, opening=None))
        for p in ('P2', 'P3'):
            for s in STANDS:
                for d in range(10):
                    jobs.append(dict(split=split, posture=p, stand=s, cell=13, dy_shift=0., draw=d,
                                     shift=25 + d % 5, opening=None))
    elif split == 'open':
        cols = [('tall%d' % k, -k * rs.PITCH_M) for k in range(6)] + [('short%d' % j, v)
                                                                       for j, v in enumerate(rs.OPENINGS['short'])]
        for label, dy in cols:
            for d in range(2):
                jobs.append(dict(split=split, posture='P1', stand=0.0, cell=13, dy_shift=dy, draw=d,
                                 shift=d, opening=label))
    else:
        raise SystemExit('unknown split')
    return jobs


def mount_apply(sensor, cam_id, nom_pos, nom_quat, rot, trans):
    """Set the sensor copy's camera to the nominal extrinsic plus the mount draw (same composition as
    head_calibration.SensorSide and navigation._head_extrinsic)."""
    qe = np.array([1., 0., 0., 0.])
    for axis, ang in zip(np.eye(3), rot):
        q = np.zeros(4)
        mj.mju_axisAngle2Quat(q, axis, ang)
        tmp = np.zeros(4)
        mj.mju_mulQuat(tmp, qe, q)
        qe = tmp
    quat = np.zeros(4)
    mj.mju_mulQuat(quat, nom_quat.copy(), qe)
    sensor.cam_quat[cam_id] = quat
    sensor.cam_pos[cam_id] = nom_pos + trans


def _atomic_write(path, text):
    """Temporary file in the same directory, then os.replace (39bs review M2)."""
    path = Path(path)
    tmp = path.with_name('.%d.' % os.getpid() + path.name + '.tmp')      # per process (finding 3)
    tmp.write_text(text)
    os.replace(tmp, path)


def _sha_file(path):
    import hashlib
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _check_manifest(out, shifts, posture_sha, xml_sha):
    """One batch manifest per store (39bs review finding 6): every lane writes or checks the same estimator hash, posture
    file hash and the store's shift range identity; a lane with a different estimator or posture is refused."""
    mp = out / 'batch_manifest.json'
    want = dict(estimator_sha256=hc.ESTIMATOR_SHA256, posture_P1_sha256=posture_sha, model_sha256=xml_sha)
    if not mp.exists():
        # per-process temporary file, published with os.link (fails if another lane published first); then both
        # lanes compare the published manifest with their own (39bs review finding 3)
        tmp = out / ('.manifest.%d.tmp' % os.getpid())
        tmp.write_text(json.dumps(dict(want, first_shift_range=shifts), indent=1) + '\n')
        try:
            os.link(tmp, mp)
        except FileExistsError:
            pass
        finally:
            if tmp.exists():
                os.unlink(tmp)                                           # removed on every path (finding 2)
    got = json.loads(mp.read_text())
    if {k: got.get(k) for k in want} != want:
        raise SystemExit('batch manifest mismatch (estimator, posture or robot model differs from this store): ' + str(mp))


def _eval_ok_and_current(ev, shift):
    return ev.get('shift') == shift and ev.get('estimator_sha256') == hc.ESTIMATOR_SHA256


def run_calibrate(args):
    root = Path(args.root)
    xml = root / 'g1_free.xml'
    out = Path(args.out)
    if out.exists() and any(out.iterdir()) and not args.resume:
        raise SystemExit('refusing a non-empty store without --resume: ' + str(out) + ' (use a fresh store for a batch)')
    out.mkdir(parents=True, exist_ok=True)
    a, b = [int(v) for v in args.shifts.split('-')]
    post, _ = load_posture(POSTURES['P1'])
    stance = post[7:50]
    _check_manifest(out, [a, b], _sha_file(POSTURES['P1']), _sha_file(xml))
    arm = hc.ArmModel(xml)
    for shift in range(a, b + 1):
        p = out / ('cal_%d.json' % shift)
        e = out / ('cal_%d_eval.json' % shift)
        if p.exists() and e.exists():
            ev = json.loads(e.read_text())
            if not _eval_ok_and_current(ev, shift) or ev.get('ok') is not True:
                raise SystemExit('shift %d: stored records are not from this estimator or not ok; refusing to skip' % shift)
            hc.load_head_calibration(p, xml)          # skip only a valid record of this estimator and model
            continue
        if p.exists():                                # a policy record without a complete pair: keep it aside, re-run
            k = 0
            while (out / ('cal_%d.stale%d.json' % (shift, k))).exists():
                k += 1
            os.replace(p, out / ('cal_%d.stale%d.json' % (shift, k)))
        t0 = time.time()
        sens = hc.SensorSide(xml, shift, stance)
        res = hc.calibrate(arm, sens.capture_all, stance, hc.pose_seed_for(shift))
        ev = dict(shift=shift, ok=bool(res['ok']), attempts_used=res['attempts_used'], log=res['log'],
                  time_s=res['time_s'], wall_s=time.time() - t0, mount_rot_deg=np.degrees(sens.rot).tolist(),
                  mount_trans_mm=(sens.trans * 1000.).tolist(), estimator_sha256=hc.ESTIMATOR_SHA256,
                  note='evaluator only; truth is not read by the policy')
        rec = None
        if res['ok']:
            rec = hc.record(res, arm)
            ev.update(truth=hc.pose_error(res['X'], sens.X_true), qa=res['qa'],
                      hand_relative=hc.hand_point_error(arm, sens, res['X'], res['obs_meta'], res['pose_arrays']))
        _atomic_write(e, json.dumps(ev, indent=1, default=float) + '\n')      # evaluator record first
        if rec is not None:
            _atomic_write(p, json.dumps(rec, indent=1) + '\n')                 # policy record last
        print('shift', shift, 'ok', res['ok'], 'attempts', res['attempts_used'], 'time_s %.0f' % res['time_s'],
              'wall %.0f s' % ev['wall_s'], flush=True)


def run_study(args):
    root = Path(args.root)
    xml = str(root / 'g1_free.xml')
    store = Path(args.store)
    si, sn = [int(v) for v in args.shard.split('/')]
    jobs = jobs_for(args.split)[si::sn]
    cells = design_b()
    policy_model = mj.MjModel.from_xml_path(xml)
    rack = rs.rack_boxes(policy_model)
    robot = rr.Robot(xml_path=xml, camera='g1_head_rgb', hand_body=rs.HAND_BODY, held_body=rs.PART_BODY)
    sensor = hc._load(xml)
    sensor.vis.quality.offsamples = 0            # 39bn defect 6: sensor copy only
    sd = mj.MjData(sensor)
    cam = sensor.camera('g1_head_rgb').id
    nom_pos = sensor.cam_pos[cam].copy()
    nom_quat = sensor.cam_quat[cam].copy()
    rack_ids = None
    qadr_sensor = int(sensor.jnt_qposadr[sensor.body_jntadr[sensor.body(rs.PART_BODY).id]])
    dep_r = mj.Renderer(sensor, height=270, width=480, max_geom=8000)
    f_px = float(intrinsics((270, 480))[0, 0])
    posts = {k: load_posture(v) for k, v in POSTURES.items()}
    cal_cache = {}

    def calibration_for(shift):
        """(X, reason): X from the policy-visible record; otherwise the reason, separated as failed or not run."""
        if shift not in cal_cache:
            p = store / ('cal_%d.json' % shift)
            e = store / ('cal_%d_eval.json' % shift)
            if p.exists() and e.exists():
                ev = json.loads(e.read_text())
                if ev.get('ok') is True and _eval_ok_and_current(ev, shift):
                    cal_cache[shift] = (hc.load_head_calibration(p, xml)[0], None)
                else:
                    cal_cache[shift] = (None, 'no_calibration:inconsistent')
            elif e.exists():
                ev = json.loads(e.read_text())
                failed_now = ev.get('ok') is False and _eval_ok_and_current(ev, shift)
                cal_cache[shift] = (None, 'no_calibration:failed' if failed_now else 'no_calibration:inconsistent')
            elif p.exists():
                cal_cache[shift] = (None, 'no_calibration:inconsistent')
            else:
                cal_cache[shift] = (None, 'no_calibration:not_run')
        return cal_cache[shift]

    need = {'P1'} if args.split in ('dev', 'open') else {'P1', 'P2', 'P3'}
    missing = sorted(need - set(POSTURES))
    if missing:
        raise SystemExit('missing posture files for split %s: %s (pass --postures)' % (args.split, ','.join(missing)))
    if Path(args.out).exists():
        raise SystemExit('refusing to append to an existing output file (duplicate-count guard): ' + args.out)
    mp = store / 'batch_manifest.json'
    if not mp.exists():
        raise SystemExit('study: the store has no batch manifest (not a completed calibration store): ' + str(store))
    man = json.loads(mp.read_text())
    if man.get('estimator_sha256') != hc.ESTIMATOR_SHA256 or man.get('model_sha256') != _sha_file(xml):
        raise SystemExit('study: the store was calibrated with another estimator or robot model')
    if man.get('posture_P1_sha256') != _sha_file(POSTURES['P1']):
        raise SystemExit('study: the P1 posture file differs from the one the store was calibrated with')
    unresolved = []
    for shift in sorted({j['shift'] for j in jobs}):      # resolve every calibration before the output is opened
        _, why = calibration_for(shift)
        if why in ('no_calibration:not_run', 'no_calibration:inconsistent'):
            unresolved.append((shift, why))
    if unresolved and not getattr(args, 'allow_partial', False):
        raise SystemExit('study: shifts without a finished calibration (store incomplete or inconsistent): %s '
                         '(finish the batch first; --allow-partial only for a documented partial study)' % unresolved)
    out = open(args.out, 'w')
    for job in jobs:
        post, part_T = posts[job['posture']]
        c = dict(cells[job['cell']])
        c['dy'] = c['dy'] + job['dy_shift']
        y_cmd = Y_CMD_P1 + job['dy_shift']
        stand = job['stand']
        pos0, q0 = dss.make_truth_pose(post, c['dx'], c['dy'], c['dyaw'], c['droll'], c['dpitch'], stand)
        T_base_post = dss.pose_T(post[:3], post[3:7])
        T_base_new = dss.pose_T(pos0, q0)
        T_part_world = T_base_new @ np.linalg.inv(T_base_post) @ part_T
        rot, trans = hc.draw_mount(job['shift'])
        mount_apply(sensor, cam, nom_pos, nom_quat, rot, trans)
        dss.set_sensor_pose(sensor, sd, pos0, q0, post[7:50])
        dss.set_held_part(sensor, sd, qadr_sensor, T_part_world)
        mj.mj_forward(sensor, sd)
        dep_r.update_scene(sd, camera='g1_head_rgb')
        dep_r.enable_depth_rendering()
        clean = dep_r.render().copy()
        dep_r.disable_depth_rendering()
        mount_apply(sensor, cam, nom_pos, nom_quat, np.zeros(3), np.zeros(3))
        gid = [STUDY_TAG, zlib.crc32(job['split'].encode()), int(job['posture'][1]), int(round(stand * 1000)),
               job['cell'], job['draw'], job['shift'], int(round(job['dy_shift'] * 1000)) + 10000]   # non-negative
        rng = np.random.default_rng(gid)
        _, roll_t, pitch_t = dss.quat_yaw_roll_pitch(q0)
        imu = rng.normal(0., IMU_SIG, 2)
        h_est = float(post[2]) + rng.normal(0., HEIGHT_SIG_M)
        ih = np.zeros(6)
        ih[:3] = rng.uniform(-INHAND_M, INHAND_M, 3)
        ih[3:] = rng.uniform(-INHAND_RAD, INHAND_RAD, 3)
        T_wrist = np.eye(4)
        sb = sd.body(rs.HAND_BODY)
        T_wrist[:3, :3] = np.array(sb.xmat).reshape(3, 3)
        T_wrist[:3, 3] = np.array(sb.xpos)
        T_true = np.linalg.inv(T_wrist) @ T_part_world
        T_est = T_true.copy()
        T_est[:3, :3] = Rotation_from_rotvec(ih[3:]) @ T_true[:3, :3]
        T_est[:3, 3] = T_true[:3, 3] + ih[:3]
        zero43 = hc.shift_zero43(job['shift'])            # same per-shift zeros as the calibration sensor
        frames = []
        for fi in range(FRAMES):
            frng = np.random.default_rng(gid + [fi, 0x51])
            depth = nav._sensor_depth(clean, frng, f_px)
            enc = np.asarray(post[7:50], float) + zero43 + frng.normal(0., np.radians(ENC_NOISE_DEG), 43)
            frames.append(rr.Frame(depth=depth, joints=enc, height_m=h_est,
                                   roll_rad=roll_t + imu[0], pitch_rad=pitch_t + imu[1], hand_T_part=T_est))
        tx, ty = float(pos0[0]), float(pos0[1])
        tyaw = float(dss.quat_yaw_roll_pitch(q0)[0])
        Xc, why_missing = calibration_for(job['shift'])
        for arm_name, calib in (('control', None), ('calibrated', Xc)):
            base = dict(split=job['split'], posture=job['posture'], stand=stand, cell=job['cell'],
                        cell_params=c, opening=job['opening'], dy_shift=job['dy_shift'], draw=job['draw'],
                        shift=job['shift'], arm=arm_name, y_cmd_m=y_cmd, truth=dict(x=tx, y=ty, yaw=tyaw))
            if arm_name == 'calibrated' and calib is None:
                base.update(ok=False, reason=why_missing, time_s=None)
                out.write(json.dumps(base, default=float) + '\n')
                continue
            t0 = time.perf_counter()
            est = rr.register_base(frames, rack, robot, stand, y_cmd_m=y_cmd, calibration=calib)
            dt = time.perf_counter() - t0
            base.update(ok=est['ok'], reason=est['reason'], time_s=dt, best=est['best'], alias=est['alias'],
                        seed_S=est.get('seed_S', []), modes=est['modes'], frame_recs=est['frames'],
                        min_frames=est['min_frames'])
            if est['ok']:
                eyaw = float(np.degrees(np.arctan2(np.sin(est['yaw_rad'] - tyaw), np.cos(est['yaw_rad'] - tyaw))))
                ey = (est['y_m'] - ty) * 1000.
                base.update(est=dict(x=est['x_m'], y=est['y_m'], yaw=est['yaw_rad'], sigma=est['sigma']),
                            ex_mm=(est['x_m'] - tx) * 1000., ey_mm=ey, eyaw_deg=eyaw,
                            e_part_mm=ey + 500. * np.radians(eyaw))
            out.write(json.dumps(base, default=float) + '\n')
            out.flush()
    out.close()


def Rotation_from_rotvec(v):
    from scipy.spatial.transform import Rotation
    return Rotation.from_rotvec(v).as_matrix()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['calibrate', 'study'])
    ap.add_argument('--root', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--store', default='')
    ap.add_argument('--shifts', default='0-49')
    ap.add_argument('--split', default='dev')
    ap.add_argument('--shard', default='0/1')
    ap.add_argument('--postures', default='', help='P1=PATH,P2=PATH,P3=PATH (posture result files)')
    ap.add_argument('--allow-partial', action='store_true', help='study: accept shifts not run or inconsistent (stated)')
    ap.add_argument('--resume', action='store_true', help='calibrate: continue a non-empty store (valid shifts skipped)')
    args = ap.parse_args()
    for item in filter(None, args.postures.split(',')):
        k, v = item.split('=', 1)
        POSTURES[k] = v
    if args.mode == 'calibrate':
        if 'P1' not in POSTURES:
            raise SystemExit('calibrate needs --postures P1=PATH')
        run_calibrate(args)
    else:
        if not args.store:
            raise SystemExit('study needs --store (the calibration directory)')
        run_study(args)


if __name__ == '__main__':
    main()
