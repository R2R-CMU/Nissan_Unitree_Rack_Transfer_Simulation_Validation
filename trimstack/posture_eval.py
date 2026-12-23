"""Per-run evaluation of the constant left posture (read-only; prints JSON).

usage: python -B -I trimstack/posture_eval.py RUN_FOLDER REF_FOLDER
Checks: settings record against the recipe arm (recipe.check_record), the left shoulder roll sensed over the run
(band 0.40 +- 0.01 when the hold is on, no ramp), the left arm posture at the stages against the reference run,
audit left contact steps, and wall time against the reference. The smallest left-arm distance is computed by
left_clearance.py on the same run (separate step, it is slow).
"""
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
from trimstack import recipe as RC  # noqa: E402

ROLL_K = 16          # left shoulder roll in the 43-joint order
ROLL_BAND = 0.01
STAGES = ('hold for visual check', 'Carry posture', 'Carry walk', 'lift', 'withdraw', 'turn trim downward')


def stage_pose(folder):
    traj = np.load(folder / 'trajectory.npz')
    ph = traj['phase'].astype(str)
    q = traj['qpos']
    out = {}
    for name in STAGES:
        idx = np.where(ph == name)[0]
        if len(idx):
            out[name] = dict(first=q[idx[0], 7 + 15:7 + 22].round(4).tolist(), last=q[idx[-1], 7 + 15:7 + 22].round(4).tolist())
    return out


def main(argv):
    run, ref = Path(argv[0]), Path(argv[1])
    cfg = json.loads((run / 'config.json').read_text())
    launch_path = run.parent / (run.name + '.launch.json')
    launch = json.loads(launch_path.read_text()) if launch_path.exists() else {}
    arm = launch.get('arm')
    traj = np.load(run / 'trajectory.npz')
    roll = traj['qpos'][:, 7 + ROLL_K]
    res = dict(run=run.name, revision=cfg.get('revision'), arm=arm, left_rest=cfg.get('left_rest'))
    if arm is None:
        res['settings_mismatches'] = ['no launch record']
    else:
        try:
            res['settings_mismatches'] = RC.check_record(RC.load('posture_pair_v2.json'), arm, cfg)
        except Exception as exc:           # reported, not hidden
            res['settings_mismatches'] = ['check failed: %s' % exc]
    on = cfg.get('left_rest') is not None
    res['roll'] = dict(min=round(float(roll.min()), 4), max=round(float(roll.max()), 4),
                       within_band=bool(np.all(np.abs(roll - 0.40) <= ROLL_BAND)) if on else None)
    audit = json.loads((run / 'audit.json').read_text())
    res['left_contact_steps'] = audit.get('left_contact_steps')
    res['stop'] = audit.get('stop')
    res['sim_seconds'] = audit.get('sim_seconds')
    res['wall_seconds'] = audit.get('wall_seconds')
    res['stage_pose'] = stage_pose(run)
    res['reference_stage_pose'] = stage_pose(ref) if (ref / 'trajectory.npz').exists() else None
    ref_audit = json.loads((ref / 'audit.json').read_text()) if (ref / 'audit.json').exists() else {}
    res['wall_vs_reference'] = (round(res['wall_seconds'] / ref_audit['wall_seconds'], 3)
                                if res['wall_seconds'] and ref_audit.get('wall_seconds') else None)
    print(json.dumps(res, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
