"""Planner-only band check for one library grasp at a grid of base offsets (DEVELOPMENT; no pass claimed).

Environment (from the caller, nothing stored here): MUJOCO_GL=egl, OMP_NUM_THREADS=1, TRIM_ROOT, TRIM_MODELS,
TRIM_HOLD_RUN (hold run directory, used with --hold truth), TRIM_CANDIDATE_LIB (grasp library json).

  --setdown on|off   on: the supported set-down is planned (plan_setdown; the release opening is not planned here).
                     off: the insert prefix only (the 39o/39q band convention).
  --hold nominal|truth   nominal: ip.candidate_in_hand_prior(candidate); truth: the hold run's recorded in-hand transform.
  --dx/--dy/--yaw    comma lists: base offsets from DOCK_BASE (dx and dy in metres, yaw in degrees about z).

Each grid point prints one JSON line: feasible, reason (planner refusal text, or null), and for the insert stages the
part-rack and hand-rack slack in mm (negative = short of the margin). Nothing is written to disk.
"""
import argparse
import json
import os
import sys

import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rr

from . import insert_bench as ib
from . import insert_plan as ip
from . import transfer_place as tp
from .motion import Unreachable

INSERT_STAGES = ('squeeze', 'raise trim', 'align at mouth', 'insert')


def _library_candidate(cid):
    lib = json.loads(ib.CANDIDATE_LIB.read_text())['candidates']
    for c in lib:
        if c['id'] == cid:
            return c
    raise SystemExit('candidate not in the library: %s' % cid)


def _base(dx, dy, yaw_deg):
    b = np.asarray(ib.DOCK_BASE, float).copy()
    b[0] += dx
    b[1] += dy
    qb = Rr.from_quat([b[4], b[5], b[6], b[3]])                       # scipy xyzw
    qn = (Rr.from_euler('z', yaw_deg, degrees=True) * qb).as_quat()
    b[3:7] = [qn[3], qn[0], qn[1], qn[2]]
    return b


def _slacks(pl, stages, lever):
    """Worst insert-stage slack: part-rack (piece to rack, minus the partrack margin) and hand-rack (body to rack, minus its margin)."""
    s_rack, s_pr = {}, None
    for nm, _sec, qs, _ff in stages:
        if nm not in INSERT_STAGES:
            continue
        for q in qs:
            d = pl.arm.d
            d.qpos[:] = q
            mj.mj_kinematics(pl.m, d)
            for b, v in pl._body_dists(q, 'rack').items():
                s_rack[b] = min(s_rack.get(b, np.inf), 1e3 * v - pl._mg(b, 'rack'))
            pose = pl._part_pose(q)
            dr = pl._pieces_dist(d, pl.rack_geoms, ip.PART_QUERY_M, (pose[:3, 3], pose[:3, :3]))[0]
            sl = 1e3 * dr - ip._margin_mm(None, 'partrack', lever)
            s_pr = sl if s_pr is None else min(s_pr, sl)
    worst_body = min(s_rack, key=s_rack.get) if s_rack else None
    return dict(partrack_min_mm=None if s_pr is None else round(float(s_pr), 2),
                hand_rack_min_mm=None if worst_body is None else round(float(s_rack[worst_body]), 2),
                hand_rack_body=worst_body)


def check_point(cand, q_hold, T0, dx, dy, yaw, setdown):
    base = _base(dx, dy, yaw)
    pl = ip.InsertPlanner(ib.ROOT, 'D01', base, torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
    pl.arm.ik_restart = tp.IK_RESTART
    row = dict(dx_cm=round(dx * 100, 2), dy_cm=round(dy * 100, 2), yaw_deg=round(yaw, 2), setdown=setdown)
    kw = dict(tp.PLACE_SETTINGS)
    try:
        if setdown:
            _segs, info = pl.plan_setdown(q_hold, T0, cand, **kw)
            stages = info['stages']          # raw qpos stages (the segments are motor-order angles)
        else:
            st = pl._plan_prefix(q_hold=q_hold, T_wrist_part=T0, candidate=cand, **kw)
            stages = st['stages']
            pl.set_in_hand(T0)
            pl.bank_stages(stages)      # the same ff conversion as the set-down path (refusals name the stage)
    except (Unreachable, ValueError) as exc:
        row.update(feasible=False, reason=str(exc)[:200], failed_stage=(str(pl.report.get('failure')).split(':')[0] if pl.report.get('failure') else None))
        return row
    row.update(feasible=True, reason=None, slack_stages='insert' + (' (set-down motion not included)' if setdown else ''))
    row.update(_slacks(pl, stages, pl._lever_part))
    return row


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--candidate', required=True, help='library candidate id')
    ap.add_argument('--setdown', choices=('on', 'off'), default='off')
    ap.add_argument('--hold', choices=('nominal', 'truth'), default='nominal')
    ap.add_argument('--dx', default='0.0')
    ap.add_argument('--dy', default='0.0')
    ap.add_argument('--yaw', default='0.0')
    a = ap.parse_args(argv)
    ip.SUPPORTED_RELEASE = a.setdown == 'on'
    cand = _library_candidate(a.candidate)
    m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
    q_hold, T_truth, _Tw = ib.hold_frames(m, ib.HOLD_RUN)
    T0 = np.asarray(ip.candidate_in_hand_prior(cand), float) if a.hold == 'nominal' else np.asarray(T_truth, float)
    for dx in [float(v) for v in a.dx.split(',')]:
        for dy in [float(v) for v in a.dy.split(',')]:
            for yaw in [float(v) for v in a.yaw.split(',')]:
                print(json.dumps(check_point(cand, q_hold, T0, dx, dy, yaw, a.setdown == 'on')), flush=True)


if __name__ == '__main__':
    sys.exit(main())
