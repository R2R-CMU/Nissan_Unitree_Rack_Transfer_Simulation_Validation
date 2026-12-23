"""Step 5: robustness of the chosen raise (alt sync_slow) to the start posture (carry posture of each recorded walk,
read from the walk trajectories in the scratch copy; the walks are read only) and to the in-hand turn of the part
(+-13 deg about each hand axis, about the grip point). Writes one JSON with the summary per case."""
import os, sys, json, numpy as np
from scipy.spatial.transform import Rotation as Rot
import raise_core as RC, raise_eval as RE, plan_raise as P
from step1_sweep import base_at

WALK_DIR = os.environ.get('RAISE_WALK_DIR', '')     # directory holding the recorded walk runs (read only)
WALKS = {name: os.path.join(WALK_DIR, name, 'trajectory.npz') for name in ('ctl-s9312-off', 'ctl-s9312-on', 'ctl-s9001-on', 'ctl-s7-on')}
ALT = 'sync_slow'

def walk_carry(path):
    z = np.load(path, allow_pickle=True)
    ph = z['phase']; q = z['qpos']
    idx = [i for i in range(len(ph)) if ph[i] == 'Carry posture']
    if not idx:
        return None, None
    r = idx[-1]
    return np.concatenate([q[r, 36:43], q[r, 19:21]]), (r, float(q[r, 21]))

def summarise(res):
    cw0 = res['clearance_worst']
    cw = {k: cw0.get(k, {'min_mm': None}) for k in ('part|rack', 'hand|rack', 'rsh|torso', 'elbow|torso', 'hand|torso')}
    return dict(T=round(res['T_total'], 2), first_violation=res['first_violation'],
                part_rack_mm=cw['part|rack']['min_mm'], hand_rack_mm=cw['hand|rack']['min_mm'], rsh_torso_mm=cw['rsh|torso']['min_mm'],
                elbow_torso_mm=cw['elbow|torso']['min_mm'], hand_torso_mm=cw['hand|torso']['min_mm'],
                arm_vel=round(res['max_arm_vel'], 3), arm_acc=round(res['max_arm_acc'], 3), limit_margin=round(res['limit_margin_min_rad'], 4),
                moment_carry=res['moment_carry_Nm'], moment_peak=res['moment_peak_Nm'], peak_over_carry=res['moment_peak_over_carry'],
                dir_rate_deg_s=res['direction_rate_max_deg_s'], hull_margin_min_mm=res['hull_margin_min_mm'], com_shift_mm=res['com_xy_shift_mm'])

def main(out):
    C = RC.Clearance()
    base = base_at(-0.40, 0.0, 0.0)
    g_h, _ = RE.grip_point(C, base)
    out_d = dict(alt=ALT, grip_h=np.round(g_h, 4).tolist(), starts={}, in_hand={})
    for name, path in WALKS.items():
        start, meta = walk_carry(path)
        if start is None:
            out_d['starts'][name] = 'no Carry posture phase'
            continue
        A0 = start
        res, _, _, _ = P.run(ALT, C=C, base=base, grip_h=g_h, start=A0)
        out_d['starts'][name] = dict(row=meta[0], pitch_walk=round(meta[1], 4), arm_waist=np.round(A0, 4).tolist(), **summarise(res))
        print(name, out_d['starts'][name]['first_violation'], out_d['starts'][name]['part_rack_mm'], flush=True)
        json.dump(out_d, open(out, 'w'), indent=1, default=float)
    nominal = RC.in_hand_T()
    T_g = np.eye(4); T_g[:3, 3] = g_h; T_gi = np.linalg.inv(T_g)
    for ax in 'xyz':
        for sgn in (+1, -1):
            R = np.eye(4); R[:3, :3] = Rot.from_rotvec(np.radians(13 * sgn) * np.eye(3)['xyz'.index(ax)]).as_matrix()
            Tv = T_g @ R @ T_gi @ nominal
            res, _, _, _ = P.run(ALT, C=C, base=base, grip_h=g_h, inh_T=Tv)
            key = 'rot_%s_%+d' % (ax, 13 * sgn)
            out_d['in_hand'][key] = summarise(res)
            print(key, out_d['in_hand'][key]['first_violation'], out_d['in_hand'][key]['part_rack_mm'], flush=True)
            json.dump(out_d, open(out, 'w'), indent=1, default=float)
    print('done', flush=True)

if __name__ == '__main__':
    main(sys.argv[1])
