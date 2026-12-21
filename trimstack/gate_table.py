"""One gate definition across stages: per grasp x stage table of minimum signed distance and margin by pair kind
(DEVELOPMENT; gate pending; NOTES 39w C).

Gate rules (one definition for every stage):
  sign   decides FEASIBILITY: a stage with a gated pair below zero is a penetration (plan refused by the stage itself).
  margin decides CLAIMS: slack = distance - margin, per gated pair kind; a claim needs slack >= 0 for every gated pair.
Pair kinds:
  rack      hand body vs rack, margin insert_plan._mg(body, 'rack') (includes the SLOT_CAL term, unchanged).
  partrack  part pieces vs rack or shelf, margin _margin_mm(None, 'partrack', lever).
  part      hand body vs held part: INTENDED while the part is in the hand (finger contact by design). Reported, not gated.
Intended contacts are excluded from the gate and listed per stage: part-shelf contact at the set-down end (the 2.5 mm
overtravel) and every hand-part contact while the part is held.

Environment as for band_check (TRIM_ROOT, TRIM_MODELS, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB, MUJOCO_GL=egl).
Usage: python -B -m trimstack.gate_table --candidate ID [--dx 0.06] [--dy 0] [--yaw 0] [--hold nominal|truth]
Prints one JSON line per stage. Nothing is written to disk.
"""
import argparse
import json
import sys

import mujoco as mj
import numpy as np

from . import insert_bench as ib
from . import insert_plan as ip
from . import transfer_place as tp
from .band_check import _base, _library_candidate
from .motion import Unreachable

HELD_STAGES = ('squeeze', 'raise trim', 'align at mouth', 'insert', 'lower', 'set-down')
SETDOWN_STAGE = 'set-down'


def stage_rows(pl, stages):
    """Per stage: worst gated rack slack (body), worst partrack slack, sign verdicts, and the intended pair kinds."""
    rows = []
    lever = pl._lever_part
    for name, _sec, qs, _ff in stages:
        rack_worst = (np.inf, None, np.inf)          # (slack mm, body, distance mm)
        pr_worst = (np.inf, np.inf)                  # (slack mm, distance mm)
        for q in qs:
            d = pl.arm.d
            d.qpos[:] = q
            mj.mj_kinematics(pl.m, d)
            for b, v in pl._body_dists(q, 'rack').items():
                sl = 1e3 * v - pl._mg(b, 'rack')
                if sl < rack_worst[0]:
                    rack_worst = (sl, b, 1e3 * v)
            pose = pl._part_pose(q)
            dr = 1e3 * pl._pieces_dist(d, pl.rack_geoms, ip.PART_QUERY_M, (pose[:3, 3], pose[:3, :3]))[0]
            sl = dr - ip._margin_mm(None, 'partrack', lever)
            if sl < pr_worst[0]:
                pr_worst = (sl, dr)
        intended = ['part (in-hand, not gated)'] if name in HELD_STAGES else []
        if name == SETDOWN_STAGE:
            intended.append('partrack: part-shelf contact at the 2.5 mm overtravel (not gated)')
        row = dict(stage=name, n=len(qs),
                   rack_body=rack_worst[1], rack_min_mm=round(rack_worst[2], 2) if rack_worst[1] else None,
                   rack_slack_mm=round(rack_worst[0], 2) if rack_worst[1] else None,
                   partrack_min_mm=round(pr_worst[1], 2) if np.isfinite(pr_worst[1]) else None,
                   partrack_slack_mm=round(pr_worst[0], 2) if np.isfinite(pr_worst[0]) else None,
                   intended=intended)
        if name == SETDOWN_STAGE:
            row['partrack'] = 'shelf contact by design: sign not gated at the set-down end'
        row['sign_ok'] = bool((rack_worst[2] >= 0.) and (name == SETDOWN_STAGE or pr_worst[1] >= 0.))
        row['margin_ok'] = bool(rack_worst[0] >= 0. and (name == SETDOWN_STAGE or pr_worst[0] >= 0.))
        rows.append(row)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--candidate', required=True)
    ap.add_argument('--dx', type=float, default=0.06)
    ap.add_argument('--dy', type=float, default=0.0)
    ap.add_argument('--yaw', type=float, default=0.0)
    ap.add_argument('--hold', choices=('nominal', 'truth'), default='nominal')
    a = ap.parse_args(argv)
    ip.SUPPORTED_RELEASE = True
    cand = _library_candidate(a.candidate)
    m = ib.model(ib.scene_for('S15', 'standard', True, ib.ROOT))
    q_hold, T_truth, _Tw = ib.hold_frames(m, ib.HOLD_RUN)
    T0 = np.asarray(ip.candidate_in_hand_prior(cand), float) if a.hold == 'nominal' else np.asarray(T_truth, float)
    pl = ip.InsertPlanner(ib.ROOT, 'D01', _base(a.dx, a.dy, a.yaw), torso_align=np.array([-0.2, 0., 0.]),
                          torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01)
    pl.arm.ik_restart = tp.IK_RESTART
    kw = dict(tp.PLACE_SETTINGS)
    try:
        _segs, info = pl.plan_setdown(q_hold, T0, cand, **kw)
    except (Unreachable, ValueError) as exc:
        print(json.dumps(dict(candidate=a.candidate, feasible=False, reason=str(exc)[:200])), flush=True)
        return 1
    print(json.dumps(dict(candidate=a.candidate, feasible=True, setdown_margin=info.get('setdown_margin'),
                          release_swept=ip.RELEASE_SWEPT, setdown_margin_gate=ip.SETDOWN_MARGIN_GATE,
                          setdown_preload=ip.SETDOWN_PRELOAD_ON)), flush=True)
    for row in stage_rows(pl, info['stages']):
        print(json.dumps(dict(candidate=a.candidate, **row)), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
