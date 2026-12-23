"""Evaluation only (simulation, rendered from recorded runs; read only). Truth is used here for rendering and scoring,
never by the estimator (see tests/test_estimator.py Leakage).

Per state (a recorded run folder and a time, or a kinematic path sample): the truth part pose is the recorded
part free joint (run states). Per draw: mount error on the outside camera (truth camera = nominal with error),
depth noise, a start pose drawn around the truth (the wrist estimate), then the estimator. Scoring at the
leading end point (max x of the part skin in the rack frame at the truth pose).

Usage (one process): truth_eval.py STATE_SPEC MOUNT(A|B) SEED0 NDRAW OUT.json [--absent] [--plant-shift-mm X]
  STATE_SPEC: run:<run_dir>:<t0>:<t1>:<dt>   (or path:<npz>:<t0>:<t1>:<dt>, or r1:<npz>:<legs npz>:<rows>)
"""
import json
import os
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cam  # noqa: E402
import cad  # noqa: E402
import estimator as E  # noqa: E402
import noise as N  # noqa: E402

ROOT = os.environ['TRIM_ROOT']                       # release model directory (read only); no default path in code
MODEL = os.path.join(ROOT, 'g1_free.xml')
PART, PART_SKIN = 'part_S15', 'part_S15_skin'
CAM_N_POS, CAM_N_AIM = (-1.0, -0.8115, 0.7), (0.25, -0.2475, 1.17)
CAM_M3_POS, CAM_M3_AIM = (-0.06, -0.2475, 0.98), (0.25, -0.2475, 1.17)
MOUNT_ID = {'A': 0, 'B': 1}


def RUN_ID(spec):
    import zlib
    return zlib.crc32(spec.encode()) & 0x7fffffff


MOUNT = {'A': (1.0, 0.1), 'B': (2.0, 0.2)}
WRONG_LEAD_MM, WRONG_ROT_DEG = 3.0, 1.5


def pose_from_qpos(q, adr):
    T = np.eye(4)
    T[:3, 3] = q[adr:adr + 3]
    w, x, y, z = q[adr + 3:adr + 7]
    T[:3, :3] = Rot.from_quat([x, y, z, w]).as_matrix()
    return T


def load_run_states(run_dir, t0, t1, dt, adr):
    z = np.load(os.path.join(run_dir, 'trajectory.npz'), allow_pickle=True)
    t, q = z['time'], z['qpos']
    out = []
    for tt in np.arange(t0, t1 + 1e-9, dt):
        i = int(np.argmin(np.abs(t - tt)))
        out.append(dict(t=float(t[i]), qpos=q[i].copy(), T=pose_from_qpos(q[i], adr),
                        name='%s@%.2f' % (os.path.basename(run_dir.rstrip('/')), t[i])))
    return out


ROUTE2_DIR = os.environ['ROUTE2_DIR']               # planner checkout (read only)


def path_states(path_npz, t0, t1, dt):
    """Kinematic insertion path (read only). Robot qpos from the planner's Workcell (same model, read only);
    the base is interpolated linearly from base_start to base_end over [0, t_join] (ASSUMPTION, see registration
    addendum); fingers at the Workcell template (the path file has no finger values); part pose = wrist @ W_start."""
    import importlib.util
    spec = importlib.util.spec_from_file_location('insert_route_ro', os.path.join(ROUTE2_DIR, 'trimstack', 'insert_route.py'))
    ir = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ir)
    z = np.load(path_npz, allow_pickle=True)
    t, q = np.asarray(z['t'], float), np.asarray(z['q'], float)
    bs, be, tj = np.asarray(z['base_start'], float), np.asarray(z['base_end'], float), float(z['t_join'])
    W0 = np.asarray(z['W_start'], float)
    cell = ir.Workcell(root=ROOT)
    out = []
    for tt in np.arange(t0, t1 + 1e-9, dt):
        i = int(np.argmin(np.abs(t - tt)))
        a = min(max(t[i] / tj, 0.0), 1.0)
        base = bs + a * (be - bs)
        cell.set_state(base, q[i, :7], q[i, 7], None)
        wp, wR = cell.wrist()
        Tw = np.eye(4); Tw[:3, :3] = wR; Tw[:3, 3] = wp
        out.append(dict(t=float(t[i]), qpos=cell.d.qpos.copy(), T=Tw @ W0, name='path@%.2f' % t[i]))
    return out


ROUTE3_DIR = os.environ['ROUTE3_DIR']               # planner helper folder (read only)
LEG_NAMES = ['left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint', 'left_knee_joint',
             'left_ankle_pitch_joint', 'left_ankle_roll_joint', 'right_hip_pitch_joint', 'right_hip_roll_joint',
             'right_hip_yaw_joint', 'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint']


def r1_states(npz, rows, legs_npz):
    """Stop/insertion path rows of a handover file that carries W (wrist to part), F (fingers), per-row base pose
    and joint values (read only). Legs come from the settled table (its last row, as the coordinator requires).
    Uses the planner helpers (read only, same calls as route3/legs_check.py). rows: list of row indices.
"""
    sys.path.insert(0, ROUTE3_DIR)
    sys.path.insert(0, ROUTE2_DIR)
    from retarget import cell
    from pose_conv import R_from_wxyz, b6_planner
    z = np.load(npz, allow_pickle=True)
    Q, RP, RQ, W, F = z['q'], z['base_ref_pos'], z['base_ref_quat'], np.asarray(z['W'], float), np.asarray(z['F'], float)
    legs = np.load(legs_npz, allow_pickle=True)
    lg = np.asarray(legs['legs'][-1], float)
    out = []
    for i in rows:
        cell.set_posture(dict(zip(LEG_NAMES, lg)))
        b6 = np.asarray(b6_planner(RP[i], R_from_wxyz(RQ[i])), float)
        cell.set_state(b6, Q[i, :7], Q[i, 7], F)
        wp, wR = cell.wrist()
        Tw = np.eye(4); Tw[:3, :3] = wR; Tw[:3, 3] = wp
        T = Tw @ W
        qpos = cell.d.qpos.copy()
        out.append(dict(t=float(z['t'][i]), qpos=qpos, T=T, name='R1row%d@%.2f' % (i, z['t'][i])))
    return out


def lead_local(scene, T):
    V = scene.part_vert_local
    W = V @ T[:3, :3].T + T[:3, 3]
    return V[int(np.argmax(W[:, 0]))]


def _rot_about_random_axis(rng, deg):
    ax = rng.normal(size=3)
    ax /= np.linalg.norm(ax)
    return Rot.from_rotvec(ax * np.radians(deg)).as_matrix()


def draw_one(est_scene, tru_scene, state, Cn, mount, rng, start=True, absent=False, plant_mm=0.0, clean=False,
             stop_pert=False, start_offset=None):
    sig_t, sig_r = MOUNT[mount]
    Ct = Cn.copy() if clean else N.mount_error(rng, sig_t, sig_r, Cn)
    T_true = state['T']
    q_truth = state['qpos'].copy()
    if stop_pert:
        # Physical truth: the held part moves with the base (base change B about the pelvis origin, rack frame), and
        # slips in the hand in the PART frame (6 mm along the part long axis, 2 deg about a random axis through the
        # part origin). The estimator keeps the nominal belief (encoder base, wrist-based start).
        dpos = rng.normal(size=3)
        dpos = dpos / np.linalg.norm(dpos) * 5e-3
        Rb = _rot_about_random_axis(rng, 0.5)
        pb = q_truth[0:3].copy()
        B = np.eye(4)
        B[:3, :3] = Rb
        B[:3, 3] = pb - Rb @ pb + dpos
        qw, qx, qy, qz = q_truth[3:7]
        xq = Rot.from_matrix(Rb @ Rot.from_quat([qx, qy, qz, qw]).as_matrix()).as_quat()
        q_truth[0:3] = pb + dpos
        q_truth[3:7] = [xq[3], xq[0], xq[1], xq[2]]
        S = np.eye(4)
        S[:3, :3] = _rot_about_random_axis(rng, 2.0)
        S[0, 3] = 6e-3 * (1 if rng.random() < 0.5 else -1)
        T_true = B @ T_true @ S
    T_render = T_true.copy()
    if absent:
        T_render[0, 3] -= 5.0                      # part moved far outside the view
    if plant_mm:
        T_render[0, 3] += plant_mm * 1e-3          # planted fault along rack x
    tru_scene.set_robot_qpos(q_truth)
    tru_scene.set_part(T_render)
    z = tru_scene.cast(Ct)['z'].reshape(cam.H, cam.W)
    if not clean:
        z = N.stereo_noise(z, rng)
    T_start = N.start_error(rng, state['T']) if start else state['T'].copy()   # start from the nominal belief
    if start_offset is not None:                                              # planted start: shift and yaw
        dt_mm, dr_deg = start_offset
        Us = np.eye(4)
        Us[:3, :3] = _rot_about_random_axis(np.random.default_rng(0), dr_deg) if dr_deg else np.eye(3)
        Us[:3, 3] = np.array([dt_mm * 1e-3, 0.0, 0.0])
        T_start = Us @ state['T']
    t0 = time.time()
    q_est = state['qpos'].copy()                       # nominal belief (encoder-based, base not perturbed)
    q_est[est_scene.part_joint_adr:est_scene.part_joint_adr + 7] = 0.0     # the estimator never reads the part joint
    r = E.estimate(est_scene, z, Cn, q_est, T_start)
    secs = time.time() - t0
    p = lead_local(est_scene, T_true)              # leading end of the TRUE part (scoring rule)
    rec = dict(ok=bool(r['ok']), reasons=r['reasons'], seconds=secs, stats={k: float(v) if np.isscalar(v) else v
                                                                             for k, v in r.get('stats', {}).items()})
    if r['T'] is not None:
        lead, orig, rot = cam.pose_error(r['T'], T_true, p)
        rec.update(lead_mm=lead, orig_mm=orig, rot_deg=rot)
    else:
        rec.update(lead_mm=None, orig_mm=None, rot_deg=None)
    if absent:
        rec['wrong'] = bool(r['ok'])                           # an accepted estimate with no part present is wrong
    elif plant_mm:
        # planted fault: the rendered part is at T_render; the estimate is scored against the rendered pose
        lead, orig, rot = cam.pose_error(r['T'], T_render, lead_local(est_scene, T_render)) if r['T'] is not None \
            else (None, None, None)
        rec.update(lead_mm=lead, orig_mm=orig, rot_deg=rot, planted_err_mm=lead)
        if r['T'] is not None:
            rec['measured_shift_mm'] = cam.pose_error(r['T'], T_true, p)[0]   # distance from the unshifted truth
        rec['wrong'] = bool(r['ok'] and lead is not None and lead > WRONG_LEAD_MM)
    else:
        rec['wrong'] = bool(r['ok'] and rec['lead_mm'] is not None and
                            (rec['lead_mm'] > WRONG_LEAD_MM or rec['rot_deg'] > WRONG_ROT_DEG))
    return rec


def main():
    spec, mount, seed0, ndraw, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
    absent = '--absent' in sys.argv
    clean = '--clean' in sys.argv
    start_on = '--no-start' not in sys.argv
    plant = 0.0
    if '--plant-shift-mm' in sys.argv:
        plant = float(sys.argv[sys.argv.index('--plant-shift-mm') + 1])
    est = cad.CadScene(MODEL, PART, PART_SKIN, hide_other_parts=True)
    tru = cad.CadScene(MODEL, PART, PART_SKIN, hide_other_parts=False)
    stop = False
    start_off = None
    if '--start-offset-mm' in sys.argv:
        start_off = (float(sys.argv[sys.argv.index('--start-offset-mm') + 1]),
                     float(sys.argv[sys.argv.index('--start-rot-deg') + 1]) if '--start-rot-deg' in sys.argv else 0.0)
    if spec.startswith('r1:'):
        _, npz, legs, rows = spec.split(':')
        states = r1_states(npz, [int(x) for x in rows.split(',')], legs)
        stop = True
    else:
        kind, run_dir, a, b, c = spec.split(':')
        if kind == 'run':
            states = load_run_states(run_dir, float(a), float(b), float(c), est.part_joint_adr)
        else:
            assert kind == 'path'
            states = path_states(run_dir, float(a), float(b), float(c))
    if '--m3' in sys.argv:
        Cn = cam.look_at(CAM_M3_POS, CAM_M3_AIM)
    else:
        Cn = cam.look_at(CAM_N_POS, CAM_N_AIM)
    results = []
    for s in states:
        for k in range(ndraw):
            rng = np.random.default_rng([seed0, RUN_ID(spec), MOUNT_ID[mount], int(round(s['t'] * 100)), k])
            rec = draw_one(est, tru, s, Cn, mount, rng, start=start_on, absent=absent, plant_mm=plant, clean=clean,
                           stop_pert=stop, start_offset=start_off)
            rec.update(state=s['name'], draw=k, mount=mount, absent=absent, plant_mm=plant)
            results.append(rec)
            print(json.dumps({k2: rec[k2] for k2 in ('state', 'draw', 'ok', 'lead_mm', 'rot_deg', 'wrong', 'seconds')}),
                  flush=True)
        with open(out, 'w') as f:      # written after every state, so an exception keeps the finished states
            json.dump(dict(spec=spec, mount=mount, seed0=seed0, ndraw=ndraw, results=results), f, indent=1, default=str)


if __name__ == '__main__':
    main()
