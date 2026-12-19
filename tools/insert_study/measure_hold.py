"""Measured in-hand transform of a run's final posture, and its drift from the library nominal (KINEMATIC read of a run).

Reads a run folder's trajectory.npz (final_qpos) and scene.xml, computes T_wrist_part = inv(wrist) @ part and compares it
with the library nominal inv(T_part_hand) of the given grasp: rotation (deg) and translation (mm) drift.
Usage: measure_hold.py RUN_FOLDER GRASP_ID OUT.json [--library LIB.json]
"""
import argparse, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
from trimstack.insert_bench import scene_for, model, ROOT
from trimstack.insert_bench import CANDIDATE_LIB, BENCH_PART


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('run', type=Path)
    ap.add_argument('grasp')
    ap.add_argument('out', type=Path)
    ap.add_argument('--library', type=Path, default=CANDIDATE_LIB)
    a = ap.parse_args(argv)
    if a.out.exists():
        sys.exit('choose a new output file')
    m = model(scene_for('S15', 'standard', True, ROOT))   # same scene as insert_bench (run scene.xml has unresolved mesh paths)
    z = np.load(a.run / 'trajectory.npz', allow_pickle=True)
    qf = np.asarray(z['final_qpos'], float)
    d = mj.MjData(m)
    d.qpos[:] = qf
    mj.mj_kinematics(m, d)
    Tw = np.eye(4); Tw[:3, :3] = d.xmat[m.body('right_wrist_yaw_link').id].reshape(3, 3)
    Tw[:3, 3] = d.xpos[m.body('right_wrist_yaw_link').id]
    Tp = np.eye(4); Tp[:3, :3] = d.xmat[m.body(BENCH_PART).id].reshape(3, 3)
    Tp[:3, 3] = d.xpos[m.body(BENCH_PART).id]
    T = np.linalg.inv(Tw) @ Tp
    cand = next(c for c in json.loads(a.library.read_text())['candidates'] if c['id'] == a.grasp)
    N = np.linalg.inv(np.asarray(cand['T_part_hand'], float))
    rot = float(np.degrees(R.from_matrix(T[:3, :3].T @ N[:3, :3]).magnitude()))
    trans = float(1e3 * np.linalg.norm(T[:3, 3] - N[:3, 3]))
    out = dict(run=a.run.name, grasp=a.grasp, T_wrist_part_measured=np.round(T, 6).tolist(),
               T_wrist_part_nominal=np.round(N, 6).tolist(), drift_rot_deg=round(rot, 2), drift_trans_mm=round(trans, 2),
               within_5mm_3deg=bool(trans <= 5.0 and rot <= 3.0), final_touch_note='run final posture (engine trajectory end)')
    a.out.write_text(json.dumps(out, indent=1))
    print(json.dumps({k: out[k] for k in ('grasp', 'drift_rot_deg', 'drift_trans_mm', 'within_5mm_3deg')}))


if __name__ == '__main__':
    main()
