"""Offline study: can the head or the right wrist camera track the destination rack through the hold? (NOTES 39bq)

Development; offline; simulation only. Truth is used ONLY to render the sensor frames (sensor side) and to score
(labelled). The estimator (trimstack/rack_track.py) sees depth, encoder readings (with their zero offsets), IMU
roll and pitch (noisy), the height prior, the rack CAD boxes and the nominal mounts.

Usage:
  TRIM_ROOT=<workcell root> rack_track_study.py --log <policy log json> --store <scratch dir> --cam head|wrist
        --scenario ideal|noise|mount05|mount01 --seed N --out <scratch json>
The output JSON holds per-frame estimates and scores. No raw frames are written to the repository.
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
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from trimstack import rack_register as rr  # noqa: E402
from trimstack import rack_track as rt  # noqa: E402
from trimstack import navigation as nav  # noqa: E402
from trimstack.vision import intrinsics  # noqa: E402
from trimstack.inhand_study import WRIST_POS, WRIST_TARGET  # noqa: E402
from trimstack.sensor_variants import look_at_axes  # noqa: E402
from validation.insert_tail_study import rack_register_study as rs  # noqa: E402

HOLD_T0 = 8.6                        # log time of the hold start (first 'step hold' row is 8.601; 10 Hz grid from 8.6)
HOLD_T1 = 28.6
PART_BODY = rs.PART_BODY
HAND_BODY = rs.HAND_BODY
IMU_SIG = np.radians(0.1)            # ASSUMED (39bq; as rack_register_study.IMU_SIG)
HEIGHT_SIG_M = 0.002                 # ASSUMED (39bq; as rack_register_study.HEIGHT_SIG_M)
ENC_OFFSET_RAD = np.radians(0.2)     # ASSUMED task value: encoder zero offset per joint (waist and right arm)
ENC_NOISE_RAD = np.radians(0.05)     # ASSUMED task value: encoder noise per sample (39bv scenarios only)
SCENARIOS = {
    'ideal': dict(noise=False, mount=None, enc=False),
    'noise': dict(noise=True, mount=None, enc=False),
    'mount05': dict(noise=True, mount=(0.5, 0.003), enc=True),
    'mount01': dict(noise=True, mount=(0.1, 0.001), enc=True),
    # 39bv (FUSION_NOTES): encoder noise 0.05 deg per sample on the waist and arm joints read by the camera chain
    'encn': dict(noise=True, mount=None, enc=True, encn=True),
    'mount05n': dict(noise=True, mount=(0.5, 0.003), enc=True, encn=True),
    'mount01n': dict(noise=True, mount=(0.1, 0.001), enc=True, encn=True),
}
IMG = (270, 480)
FOVY = 42.
K = intrinsics(IMG)
F_PX = float(K[0, 0])


def wrist_mount_T():
    ax = np.array([float(v) for v in look_at_axes(WRIST_POS, WRIST_TARGET).split()]).reshape(2, 3)
    R = np.column_stack([ax[0], ax[1], np.cross(ax[0], ax[1])])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = WRIST_POS
    return T


def build_model(root, mount_err=None):
    """Model with the wrist camera added in the right_wrist_yaw_link body (as inhand_study.build_wrist_root).
    mount_err: None, or (R_err, t_err) applied to both cameras as a constant error in the camera frame."""
    spec = mj.MjSpec.from_file(str(Path(root) / 'g1_free.xml'))
    cam = spec.body(HAND_BODY).add_camera()
    cam.name = 'wrist_cam'
    cam.pos = WRIST_POS
    T = wrist_mount_T()
    q = np.zeros(4)
    mj.mju_mat2Quat(q, T[:3, :3].ravel())
    cam.quat = q
    cam.fovy = FOVY
    m = spec.compile()
    if mount_err is not None:
        for cname, (Re, te) in mount_err.items():
            cid = m.camera(cname).id
            qe = np.zeros(4)
            mj.mju_mat2Quat(qe, Re.ravel())
            qn = m.cam_quat[cid].copy()
            qout = np.zeros(4)
            mj.mju_mulQuat(qout, qn, qe)
            m.cam_quat[cid] = qout
            m.cam_pos[cid] = m.cam_pos[cid] + te
    return m


def policy_pol(m):
    """Policy-side kinematic state, as rack_register.Robot.policy() builds it, for this model (with the wrist cam)."""
    pelvis = m.body('pelvis').id
    robot_bodies = set()
    for b in range(m.nbody):
        x = b
        while x != 0:
            if x == pelvis:
                robot_bodies.add(b)
                break
            x = m.body_parentid[x]
    robot_geoms = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] in robot_bodies], int)
    held = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(PART_BODY).id], int)
    m.geom_group[:] = 5
    m.geom_group[robot_geoms] = 0
    m.geom_group[held] = 1
    jid = m.body_jntadr[m.body(PART_BODY).id]
    return dict(model=m, data=mj.MjData(m), held_qadr=int(m.jnt_qposadr[jid]), renderer=None, cam_nominal=None)


def set_truth(m, d, H, i):
    """Simulator state at logged row i (truth). Encoder readings are the joint truth in the log (checked: FK
    closure 0.1 mm); left arm and left hand are not logged and stay at zero (hanging)."""
    d.qpos[:] = m.qpos0                 # 39bq review fix: other parts keep their model placement
    d.qpos[0:7] = H['base7'][i]
    d.qpos[7:19] = H['enc_legs'][i]
    d.qpos[19:22] = H['enc_waist'][i]
    d.qpos[36:43] = H['enc_arm'][i]
    d.qpos[43:50] = H['fing_q'][i]
    qa = m.jnt_qposadr[m.body_jntadr[m.body(PART_BODY).id]]
    d.qpos[qa:qa + 3] = H['part_pos'][i] / 1000.
    d.qpos[qa + 3:qa + 7] = H['part_quat'][i]
    mj.mj_kinematics(m, d)
    mj.mj_camlight(m, d)            # camera poses (as rack_register._level_pose and inhand._fk)


def level_read(pol, joints, roll, pitch):
    return rt.level_pose(pol, joints, roll, pitch)


def joints43(H, i):
    """Policy joint vector in rack_register order (qpos 7:50 = joints 0:43): legs 0:12, waist 12:15,
    left arm 15:22, left hand 22:29, right arm 29:36, right hand 36:43. Left arm and hand are zero (not logged)."""
    j = np.zeros(43)
    j[0:12] = H['enc_legs'][i]
    j[12:15] = H['enc_waist'][i]
    j[29:36] = H['enc_arm'][i]
    j[36:43] = H['fing_q'][i]
    return j


def rot_T(R, p):
    return rt.make_T(R, p)


def euler_level(Rw):
    """Roll and pitch of the pelvis attitude (world rotation with yaw removed), rack_register convention:
    R = Rz(yaw) Ry(pitch) Rx(roll)."""
    yaw = np.arctan2(Rw[1, 0], Rw[0, 0])
    M = rr._rz(-yaw) @ Rw
    roll = -np.arcsin(np.clip(M[1, 2], -1, 1))
    pitch = np.arctan2(M[0, 2], M[2, 2])
    return roll, pitch, yaw


def render(rend, m, d, cam, groups):
    opt = mj.MjvOption()
    opt.geomgroup[:] = 0
    for g in groups:
        opt.geomgroup[g] = 1
    rend.update_scene(d, camera=cam, scene_option=opt)
    rend.enable_depth_rendering()
    try:
        return rend.render().copy()
    finally:
        rend.disable_depth_rendering()


def set_groups(m):
    """Sensor-side groups: 0 floor and other, 1 held part, 2 rack, 3 robot bodies under pelvis."""
    pelvis = m.body('pelvis').id
    robot_bodies = set()
    for b in range(m.nbody):
        x = b
        while x != 0:
            if x == pelvis:
                robot_bodies.add(b)
                break
            x = m.body_parentid[x]
    m.geom_group[:] = 0
    for g in range(m.ngeom):
        if m.geom_bodyid[g] in robot_bodies:
            m.geom_group[g] = 3
        if m.geom(g).name.startswith('target'):
            m.geom_group[g] = 2
        if m.geom_bodyid[g] == m.body(PART_BODY).id:
            m.geom_group[g] = 1


def rack_from_model(m):
    return rs.rack_boxes(m)


def cam_truth(m, d, cam):
    c = d.cam(cam)
    return np.array(c.xmat, float).reshape(3, 3), np.array(c.xpos, float)


def hand_truth(H, i):
    """Right hand (right_wrist_yaw_link) world pose from the log (wxyz quaternion)."""
    q = H['hand_quat'][i]
    R = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
    return R, H['hand_pos'][i] / 1000.


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', required=True)
    ap.add_argument('--npz', required=True, help='10 Hz hold rows cached from the log (scratch)')
    ap.add_argument('--store', required=True)
    ap.add_argument('--cam', choices=['head', 'wrist'], required=True)
    ap.add_argument('--scenario', choices=list(SCENARIOS), required=True)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', required=True)
    ap.add_argument('--t-end', type=float, default=HOLD_T1)
    a = ap.parse_args()
    root = os.environ['TRIM_ROOT']
    sc = SCENARIOS[a.scenario]
    rng = np.random.default_rng([a.seed, 0x39B, 1 if a.cam == 'head' else 2])
    H = dict(np.load(a.npz))
    dlog = json.load(open(a.log))
    draw = dlog['stand']['draw_base']
    stand_m = 0.01                      # commanded stand-off: x = -0.51 (policy draw), rack_register x0 = -(0.50 + s)
    y_cmd = float(draw[1])              # commanded lateral origin (policy draw, 0.0725 m)
    del dlog
    cam_name = 'g1_head_rgb' if a.cam == 'head' else 'wrist_cam'
    # sensor-side mount errors (constant per draw); estimator uses the nominal mounts
    if sc['mount'] is not None:
        ang_deg, tr_m = sc['mount']
        mount_err = {}
        for cn in ('g1_head_rgb', 'wrist_cam'):
            Rv = Rot.from_rotvec(np.radians(rng.uniform(-ang_deg, ang_deg, 3))).as_matrix()
            tv = rng.uniform(-tr_m, tr_m, 3)
            mount_err[cn] = (Rv, tv)
    else:
        mount_err = None
    # sensor model (truth render) and policy model (nominal mounts, own kinematics)
    ms = build_model(root, mount_err)
    set_groups(ms)
    ds = mj.MjData(ms)
    mp = build_model(root, None)
    pol = policy_pol(mp)
    dp = pol['data']
    rend = mj.Renderer(ms, height=IMG[0], width=IMG[1], max_geom=8000)
    rend_p = mj.Renderer(mp, height=IMG[0], width=IMG[1], max_geom=8000)
    pol['renderer'] = rend_p
    rack = rack_from_model(mp)
    robot = type('R', (), {})()      # duck type for rack_register._masks (camera, shape, hand_body)
    robot.camera = cam_name
    robot.shape = IMG
    robot.hand_body = HAND_BODY
    Thand_cam = wrist_mount_T()
    # 10 Hz frames (the cached rows are 100 Hz): rows on the 0.1 s grid from the hold start
    k10 = (H['t'] - HOLD_T0) * 10.
    idx = np.nonzero((np.abs(k10 - np.round(k10)) < 0.02) & (k10 > -0.5) & (H['t'] <= a.t_end + 1e-6))[0]
    n_frames = len(idx)
    # arm and waist encoder zero offsets (estimator side only), drawn once per draw
    off = np.zeros(43)
    if sc['enc']:
        off[12:15] = rng.uniform(-ENC_OFFSET_RAD, ENC_OFFSET_RAD, 3)
        off[29:36] = rng.uniform(-ENC_OFFSET_RAD, ENC_OFFSET_RAD, 7)
    # in-hand part estimate (39bk budget, assumed): truth in-hand transform plus U(3.4 mm, 1 deg) per axis
    i0 = idx[0]
    R_h, p_h = hand_truth(H, i0)
    Rp = Rot.from_quat([H['part_quat'][i0][1], H['part_quat'][i0][2], H['part_quat'][i0][3], H['part_quat'][i0][0]]).as_matrix()
    T_hp = rt.inv_T(rt.make_T(R_h, p_h)) @ rt.make_T(Rp, H['part_pos'][i0] / 1000.)
    if sc['noise']:
        e_t = rng.uniform(-0.0034, 0.0034, 3)
        e_r = Rot.from_rotvec(np.radians(rng.uniform(-1, 1, 3))).as_matrix()
        T_hp = rt.make_T(e_r @ T_hp[:3, :3], T_hp[:3, 3] + e_t)

    enc_rng = np.random.default_rng([a.seed, 0x39C, 5])
    def read_joints(joints_full):
        """Encoder reading (policy side): zero offsets plus, in the 39bv scenarios, noise on waist and arm."""
        j = joints_full + off
        if sc.get('encn', False):
            m = np.zeros(43)
            m[12:15] = 1.
            m[29:36] = 1.
            j = j + enc_rng.normal(0., ENC_NOISE_RAD, 43) * m
        return j
    # ---- sensor side, per frame: truth render (full, rack only, robot only, part only) and noisy depth
    frames = []
    t_start = time.perf_counter()
    depth_rng = np.random.default_rng([a.seed, 0x5E4, 3])
    for j, i in enumerate(idx):
        t = float(H['t'][i])
        set_truth(ms, ds, H, i)
        dep_full = render(rend, ms, ds, cam_name, [0, 1, 2, 3])
        dep_rack = render(rend, ms, ds, cam_name, [2])
        dep_rob = render(rend, ms, ds, cam_name, [3])
        dep_part = render(rend, ms, ds, cam_name, [1])
        Rc, pc = cam_truth(ms, ds, cam_name)
        if sc['noise']:
            dep_obs = nav._sensor_depth(dep_full, depth_rng, F_PX)
        else:
            dep_obs = dep_full.astype(np.float32)
        head_obs = None
        if j < 3:
            # the key frame always comes from the head camera (no truth; rack_register.register_base)
            if cam_name == 'g1_head_rgb':
                head_obs = dep_obs
            else:
                dep_head = render(rend, ms, ds, 'g1_head_rgb', [0, 1, 2, 3])
                head_obs = nav._sensor_depth(dep_head, depth_rng, F_PX) if sc['noise'] else dep_head.astype(np.float32)
        frames.append(dict(t=t, i=int(i), dep_obs=dep_obs, dep_full=dep_full, dep_rack=dep_rack, dep_rob=dep_rob,
                           dep_part=dep_part, Rc=Rc, pc=pc, head_obs=head_obs))
    t_render = time.perf_counter() - t_start
    # ---- policy side readings
    rd_rng = np.random.default_rng([a.seed, 0x1B, 4])
    est = []
    prev = None
    prev_t = None
    # key frame from the head camera at hold start (rack_register.register_base; no truth)
    frames_key = []
    head_pol = pol
    for j in range(min(3, n_frames)):
        i = idx[j]
        joints = H['enc_legs'][i]
        joints_full = joints43(H, i)
        joints_read = read_joints(joints_full)
        if sc['noise']:
            roll_m, pitch_m, _ = euler_level(Rot.from_quat([H['base7'][i][4], H['base7'][i][5], H['base7'][i][6], H['base7'][i][3]]).as_matrix())
            roll_m += rd_rng.normal(0, IMU_SIG)
            pitch_m += rd_rng.normal(0, IMU_SIG)
            h_m = float(H['skill_height'][i]) + rd_rng.normal(0, HEIGHT_SIG_M)
        else:
            Rw = Rot.from_quat([H['base7'][i][4], H['base7'][i][5], H['base7'][i][6], H['base7'][i][3]]).as_matrix()
            roll_m, pitch_m, _ = euler_level(Rw)
            h_m = float(H['base7'][i][2])
        frames_key.append(rr.Frame(depth=frames[j]['head_obs'], joints=joints_read, height_m=h_m, roll_rad=roll_m,
                                   pitch_rad=pitch_m, hand_T_part=T_hp))
    rob_head = rr.Robot(xml_path=str(Path(root) / 'g1_free.xml'), camera='g1_head_rgb', hand_body=HAND_BODY,
                        held_body=PART_BODY)
    t_key0 = time.perf_counter()
    key = rr.register_base(frames_key, rack, rob_head, stand_m, y_cmd_m=y_cmd)
    t_key = time.perf_counter() - t_key0
    out = dict(cam=a.cam, scenario=a.scenario, seed=a.seed, n_frames=n_frames, key=dict(ok=key['ok'], reason=key['reason'],
               x=key.get('x_m'), y=key.get('y_m'), yaw=key.get('yaw_rad'), seconds=t_key),
               mount_err=None if mount_err is None else {k: [np.degrees(Rot.from_matrix(v[0]).magnitude()).item(),
                                                                float(np.linalg.norm(v[1]))] for k, v in mount_err.items()},
               enc_offsets_deg=np.degrees(off[12:15]).round(3).tolist() + np.degrees(off[29:36]).round(3).tolist())
    if not key['ok']:
        out['status'] = 'key_refused'
        json.dump(out, open(a.out, 'w'), indent=1)
        return
    # key camera pose in the world (level camera pose composed with the key base pose)
    h_key = float(np.median([f.height_m for f in frames_key]))
    rk = key['yaw_rad']
    Rz = rr._rz(rk)
    b = np.array([key['x_m'], key['y_m'], h_key])
    i0 = idx[0]
    joints_full0 = joints43(H, i0)
    joints_read0 = read_joints(joints_full0)
    roll0, pitch0 = frames_key[0].roll_rad, frames_key[0].pitch_rad
    d = level_read(pol, joints_read0, roll0, pitch0)
    if a.cam == 'head':
        Rl, pl = rt.cam_pose_level(pol, joints_read0, roll0, pitch0, 'g1_head_rgb')
    else:
        Rh = np.array(d.body(HAND_BODY).xmat, float).reshape(3, 3)
        ph = np.array(d.body(HAND_BODY).xpos, float)
        Rl = Rh @ Thand_cam[:3, :3]
        pl = ph + Rh @ Thand_cam[:3, 3]
    R0 = Rz @ Rl
    O0 = b + Rz @ pl
    prev = (R0, O0)                    # the key pose is the first accepted reference (G1 gate)
    prev_t = frames[0]['t']
    # per frame tracking
    t_comp = []
    for j in range(n_frames):
        f = frames[j]
        i = f['i']
        joints_full = joints43(H, i)
        joints_read = read_joints(joints_full)
        base7 = H['base7'][i]
        Rw = Rot.from_quat([base7[4], base7[5], base7[6], base7[3]]).as_matrix()
        roll_t, pitch_t, _ = euler_level(Rw)
        if sc['noise']:
            roll_m = roll_t + rd_rng.normal(0, IMU_SIG)
            pitch_m = pitch_t + rd_rng.normal(0, IMU_SIG)
        else:
            roll_m, pitch_m = roll_t, pitch_t
        tc0 = time.perf_counter()
        T_hp_use = T_hp
        keep = rt.keep_mask(robot, pol, joints_read, roll_m, pitch_m, f['dep_obs'], T_hp_use)
        r, z = rt.camera_rays(f['dep_obs'], K, keep)
        # prior: IMU roll and pitch with the yaw of the warm start
        if prev is None:
            R_w, O_w = R0, O0
        else:
            R_w, O_w = prev
        yaw_prev = np.arctan2(R_w[1, 0], R_w[0, 0])
        if a.cam == 'head':
            Rl_i, pl_i = rt.cam_pose_level(pol, joints_read, roll_m, pitch_m, 'g1_head_rgb')
        else:
            d_i = level_read(pol, joints_read, roll_m, pitch_m)
            Rh = np.array(d_i.body(HAND_BODY).xmat, float).reshape(3, 3)
            Rl_i = Rh @ Thand_cam[:3, :3]
        # 39bq review fix: the warm-start yaw is applied once (Rl_i already carries its own level yaw)
        R_imu = rr._rz(yaw_prev - np.arctan2(Rl_i[1, 0], Rl_i[0, 0])) @ Rl_i
        fit = rt.fit_pose(rack, r, z, R_w, O_w, R_imu)
        tc = time.perf_counter() - tc0
        if not fit.get('ok', False):
            est.append(dict(t=f['t'], ok=False, reason=fit.get('reason', ''), T=None))
            continue
        t_comp.append(tc)                       # 39bq review fix: compute time of accepted frames only
        R_e, O_e = fit['R'], fit['O']
        if prev is not None and not rt.jump_ok(prev[0], prev[1], R_e, O_e, f['t'] - prev_t):
            est.append(dict(t=f['t'], ok=False, reason='jump', T=None))
            continue
        prev = (R_e, O_e)
        prev_t = f['t']
        if a.cam == 'head':
            d_i = level_read(pol, joints_read, roll_m, pitch_m)
            Rcam_L = np.array(d_i.cam('g1_head_rgb').xmat, float).reshape(3, 3)
            pcam_L = np.array(d_i.cam('g1_head_rgb').xpos, float)
            Rhand_L = np.array(d_i.body(HAND_BODY).xmat, float).reshape(3, 3)
            phand_L = np.array(d_i.body(HAND_BODY).xpos, float)
            T_cam_hand = rt.inv_T(rt.make_T(Rcam_L, pcam_L)) @ rt.make_T(Rhand_L, phand_L)
            T_hand = rt.make_T(R_e, O_e) @ T_cam_hand
        else:
            T_hand = rt.make_T(R_e, O_e) @ rt.inv_T(Thand_cam)
        est.append(dict(t=f['t'], ok=True, reason='', R=R_e, O=O_e, T_hand=T_hand, n_inl=fit['n_inl'],
                        rms=fit['rms'], share=fit['share'], sig_t=fit['sig_t_m'].tolist(),
                        sig_r=fit['sig_r_rad'].tolist(), iters=fit['iters'], tc=tc))
    # ---- scoring (truth used here only), depth-only information at the truth pose for visibility
    rows = []
    for j, f in enumerate(frames):
        i = f['i']
        R_t, p_t = hand_truth(H, i)
        e = est[j]
        row = dict(t=round(f['t'] - HOLD_T0, 4), ok=bool(e['ok']))
        if not e['ok']:
            row['reason'] = e.get('reason', '')
        if e['ok']:
            Th = e['T_hand']
            row['err_mm'] = (Th[:3, 3] - p_t).tolist()
            row['err_mm'] = [1000 * v for v in row['err_mm']]
            row['pos_est_mm'] = (1000 * Th[:3, 3]).tolist()     # 39bv: the estimator output (hand position, rack frame)
            row['R_hand_est'] = Th[:3, :3].tolist()
            row['tc_ms'] = 1000 * e['tc']
            row['n_inl'] = e['n_inl']
            row['rms_mm'] = 1000 * e['rms'] if e['rms'] == e['rms'] else None
            row['sig_t_mm'] = [1000 * v for v in e['sig_t']]
            row['sig_r_deg'] = [float(np.degrees(v)) for v in e['sig_r']]
        Rcam_t = f['Rc']
        pcam_t = f['pc']
        rk_ = rt.inv_T(rt.make_T(Rcam_t, pcam_t))
        # visibility: rack visible pixels, occlusion classes, valid range, from truth render
        vis_rack = (f['dep_rack'] > .15) & (f['dep_rack'] < 3.)
        occl = vis_rack & (f['dep_full'] < f['dep_rack'] - .01) & (f['dep_full'] > 0)   # 39bq review fix: near occluders kept
        occl_rob = occl & (np.abs(f['dep_rob'] - f['dep_full']) < .02)
        occl_part = occl & (np.abs(f['dep_part'] - f['dep_full']) < .02)
        row['vis'] = dict(rack_px=int(vis_rack.sum()), occl_px=int(occl.sum()), occl_robot_px=int(occl_rob.sum()),
                          occl_part_px=int(occl_part.sum()), rack_min_m=float(f['dep_rack'][vis_rack].min()) if vis_rack.any() else None,
                          rack_med_m=float(np.median(f['dep_rack'][vis_rack])) if vis_rack.any() else None,
                          below_min_px=int(np.sum((f['dep_rack'] > 0) & (f['dep_rack'] <= .15))))
        # depth-only information of the camera at the truth pose (visibility per axis; no masks)
        r_t, z_t = rt.camera_rays(f['dep_obs'], K, np.ones(f['dep_obs'].shape, bool))
        info_t = rt.depth_info(rack, r_t, z_t, Rcam_t, pcam_t)
        row['info_truth'] = dict(sig_t_mm=[1000 * v for v in info_t['sig_t_m']],
                                 sig_r_deg=[float(np.degrees(v)) for v in info_t['sig_r_rad']],
                                 n_inl=info_t['n_inl'], face_classes=info_t['face_classes'])
        rows.append(row)
    out.update(status='ok', rows=rows, t_render_s=t_render, t_compute_median_ms=1000 * float(np.median(t_comp)),
               t_compute_p95_ms=1000 * float(np.percentile(t_comp, 95)), refusals=int(sum(not e['ok'] for e in est)),
               n_frames=n_frames)
    json.dump(out, open(a.out, 'w'), indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))


if __name__ == '__main__':
    main()
