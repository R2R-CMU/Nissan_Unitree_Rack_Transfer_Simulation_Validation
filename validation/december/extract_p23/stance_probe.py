"""Planner-only stance search for multi-stroke extraction (development; gate pending). No dynamics.

The robot base is moved from its nominal dock by (dx, dy, yaw) about world z. dx < 0 steps back from the rack.
The feet move with the base. The planner (trimstack.motion.Pick, unedited) is called with that stance; its module
`dock_qpos` is wrapped for the duration of the probe so the planner's internal references to the dock use the
same stance. The part estimate at each pre-pull is the part pose settled on the full rack by the floating-hand
bench with the hand parked away (tipped where it tips), mapped to world by the slot position.

  strokes:  end-grasp strokes from the library, pre-pull d -> d + p (insert_pull, 0.05-0.30 m)
  regrasp:  given candidates at their pull pose: planner acceptance (its approach is frontal, along world +x) for
            final withdraws; and right-arm IK + static checks along the candidate's own approach (window_screen)

Usage: python -B stance_probe.py PART SLOT LIBRARY.json OUT.jsonl --dx .. --dy .. --yaw .. --prepull .. --pull ..
       [--regrasp CANDIDATES.json --final ..]
CANDIDATES.json: {"candidates": [... each with d1_m ...]} (e.g. window_screen selected_w1.json).
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import trimstack.motion as M  # noqa: E402
from trimstack import grasp_window as W  # noqa: E402
from trimstack.grasp_bench import Bench  # noqa: E402
from trimstack.grasps import rank  # noqa: E402
from trimstack.job import ROOT  # noqa: E402

DOCK = M.dock_qpos


def stance_qpos(q, dx, dy, yaw_deg):
    """Move the floating base of a qpos by (dx, dy) in world and yaw about world z."""
    q = np.asarray(q, float).copy()
    q[0] += dx
    q[1] += dy
    R = Rot.from_quat(np.roll(q[3:7], -1))
    q[3:7] = np.roll((Rot.from_euler('z', yaw_deg, degrees=True) * R).as_quat(), 1)
    return q


class Stance:
    """Context manager: the planner's dock_qpos returns the shifted stance."""

    def __init__(self, dx, dy, yaw):
        self.s = (dx, dy, yaw)

    def __enter__(self):
        M.dock_qpos = lambda root, slot: stance_qpos(DOCK(root, slot), *self.s)
        return self

    def __exit__(self, *exc):
        M.dock_qpos = DOCK


def settled_world(pid, slot, d1):
    """Settled part pose in world at pull d1 (None if it falls), plus tilt (deg) and drop (mm)."""
    b = Bench(ROOT, pid, spec={'source_slot': slot, 'setback_m': 0.006 - d1})
    level = b.T.copy()
    try:
        _, creep, drop = W.settle_pulled(b)
    except RuntimeError:
        return None, None, None
    T = b.T.copy()
    tilt = float(np.degrees(np.linalg.norm(Rot.from_matrix(T[:3, :3] @ level[:3, :3].T).as_rotvec())))
    T[:3, 3] += np.asarray(b.slot['pos'], float)
    return T, tilt, drop


def pick(slot, T, cands, **kw):
    try:
        p = M.Pick(ROOT, slot, T, cands, start=M.dock_qpos(ROOT, slot), **kw)
        return dict(ok=p.candidate is not None, candidate=p.candidate['id'] if p.candidate else None,
                    rejected=sorted({r['reason'][:70] for r in p.rejected}))
    except M.Unreachable as e:   # range/config errors (plain ValueError) propagate
        return dict(ok=False, candidate=None, rejected=[str(e)[:70]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('part')
    ap.add_argument('slot')
    ap.add_argument('library')
    ap.add_argument('out')
    fl = lambda s: [float(x) for x in s.split(',')]
    ap.add_argument('--dx', type=fl, default=[0.])
    ap.add_argument('--dy', type=fl, default=[0.])
    ap.add_argument('--yaw', type=fl, default=[0.])
    ap.add_argument('--prepull', type=fl, default=[0.])
    ap.add_argument('--pull', type=fl, default=[0.085])
    ap.add_argument('--regrasp')
    ap.add_argument('--final', type=fl, default=[0.30])
    a = ap.parse_args()
    lib = json.loads(Path(a.library).read_text())
    regrasp = json.loads(Path(a.regrasp).read_text())['candidates'] if a.regrasp else []
    poses = {}
    for d in sorted(set(a.prepull) | {c['d1_m'] for c in regrasp}):
        poses[d] = settled_world(a.part, a.slot, d)
        print('settled', d, 'falls' if poses[d][0] is None else (round(poses[d][1], 2), round(poses[d][2], 1)), flush=True)
    from window_screen import ik_check  # noqa: E402
    with open(a.out, 'a') as fh:
        for dx in a.dx:
            for dy in a.dy:
                for yaw in a.yaw:
                    t0 = time.time()
                    row = dict(part=a.part, slot=a.slot, dx=dx, dy=dy, yaw=yaw, strokes=[], regrasp=[])
                    with Stance(dx, dy, yaw):
                        for d in a.prepull:
                            T = poses[d][0]
                            for p in a.pull:
                                if T is None:
                                    r = dict(ok=False, candidate=None, rejected=['part falls at this pre-pull'])
                                else:
                                    opts = rank(lib, T, limit=max(8, len(lib['candidates'])))
                                    r = pick(a.slot, T, opts, **({} if p == .085 else dict(insert_pull_m=p)))
                                row['strokes'].append(dict(prepull=d, pull=p, tilt_deg=poses[d][1], **r))
                        if regrasp:
                            arm = M._Arm(ROOT)
                            start = M.dock_qpos(ROOT, a.slot)
                            other = start.copy()
                            other[36:43] = M._layout(Path(ROOT))[0][a.slot]['qpos_at_target'][36:43]
                            for c in regrasp:
                                T = poses[c['d1_m']][0]
                                if T is None:
                                    continue
                                H = T @ np.asarray(c['T_part_hand'], float)
                                Hp = T @ np.asarray(c['T_part_pregrasp'], float)
                                try:
                                    own = ik_check(arm, start, other, Hp, H, arm.fingers_q(c['open']),
                                                   arm.fingers_q(c['close']))
                                except (ValueError, KeyError) as e:
                                    own = f'candidate not usable: {e}'[:70]
                                fin = {f'{f:.3f}': pick(a.slot, T, [c], pull_m=f) for f in a.final}
                                row['regrasp'].append(dict(candidate=c['id'], d1=c['d1_m'], own_approach=own or 'ok',
                                                           planner=fin))
                    row['wall_s'] = round(time.time() - t0, 1)
                    fh.write(json.dumps(row) + '\n')
                    fh.flush()
                    ok = [(s['prepull'], s['pull']) for s in row['strokes'] if s['ok']]
                    rg = [(r['candidate'], r['own_approach'] == 'ok', [f for f, v in r['planner'].items() if v['ok']])
                          for r in row['regrasp']]
                    print(dx, dy, yaw, 'strokes', ok, 'regrasp', [x for x in rg if x[1] or x[2]], row['wall_s'], flush=True)


if __name__ == '__main__':
    main()
