"""NOTES 39bg planner probe (offline; no sims). Usage:
  base_probe_39bg.py ablate OUT.json          recorded E base, one component at a time set back to DOCK_BASE (plain search)
  base_probe_39bg.py search OUT.json METHOD IK BUDGET_S ANCHORS
      METHOD plain|waist|nudge|staged, IK 0|1 (planner.arm.ik_restart), BUDGET_S used by staged only (wall clock, existing code),
      ANCHORS a string of E,F,N.
The release flags of the bench-ms milestone are set in the environment here (the planner reads them at import), with the
bench-ms settings: squeeze 0.0, hold_fingers = plan posture finger part, closed_from_hold. Inputs: place_tolerance_inputs.json
(E pose and recorded base, candidate, order, plan posture) and the align-hold fused estimate for F (study loader, copied)."""
import json, os, sys, time
from pathlib import Path

for _k in ('TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_RELEASE_SWEPT', 'TRIM_RELEASE_START_DEPTH', 'TRIM_SETDOWN_PRELOAD', 'TRIM_RETRACT_REVERSED'):
    os.environ[_k] = '1'
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
import numpy as np
from scipy.spatial.transform import Rotation as _R
from trimstack import insert_bench as ib, transfer_place as tp
from trimstack.insert_plan import InsertPlanner, Unreachable

INPUTS = HERE / 'place_tolerance_inputs.json'
ALIGN = HERE / 'estimator_study_align_20261221.json'
LABELS = ('align_hold t=7.451', 'align_hold t=7.551', 'align_hold t=7.651')


def fused():
    recs = json.loads(ALIGN.read_text())['records']
    Ts = []
    for lab in LABELS:
        cand = None
        for r in recs:
            if r.get('label') != lab:
                continue
            if r.get('ok') and r.get('T'):
                cand = np.asarray(r['T'], float); break
            p2 = r.get('pass2')
            if isinstance(p2, dict) and p2.get('ok') and p2.get('T'):
                cand = np.asarray(p2['T'], float); break
        Ts.append(cand)
    T = np.eye(4)
    T[:3, 3] = np.mean([x[:3, 3] for x in Ts], axis=0)
    T[:3, :3] = _R.from_matrix([x[:3, :3] for x in Ts]).mean().as_matrix()
    return T


d = json.loads(INPUTS.read_text())
REC_BASE = np.asarray(d['base'], float)
PLAN_JOINTS = np.asarray(d['plan_joints'], float)
ORDER = np.asarray(d['order'], int)
CAND = d['candidate']
T_OF = dict(E=np.asarray(d['T_wrist_part'], float), F=fused(), N=np.linalg.inv(np.asarray(d['T_part_hand'], float)))


def yaw_deg(b):
    return float(np.degrees(2 * np.arctan2(b[6], b[3])))


def planner_for(base):
    pl = InsertPlanner(ib.ROOT, 'D01', base, torso_align=np.array([-0.2, 0., 0.]), torso_end=np.array([0.85, 0.30, 0.40]),
                       z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')
    pl.clear_fingers = None
    return pl


def kw_bench():
    return dict(tp.PLACE_SETTINGS, squeeze=0.0)


def run_one(pl, T, method, budget=None):
    q = np.zeros(50); q[7:50] = PLAN_JOINTS
    hf = PLAN_JOINTS[-7:].copy()
    t0 = time.time()
    rec = dict(ok=True, reason=None, wall_s=None)
    try:
        if method == 'plain':
            segs = pl.plan(q, T, CAND, hold_fingers=hf, closed_from_hold=True, **kw_bench())
        elif method == 'waist':
            segs = pl.plan_waist_search(q, T, CAND, hold_fingers=hf, closed_from_hold=True, **kw_bench())
        elif method == 'nudge':
            segs = pl.plan_nudge_search(q, T, CAND, hold_fingers=hf, closed_from_hold=True, **kw_bench())
        elif method == 'staged':
            segs = pl.plan_staged_search(q, T, CAND, budget_s=float(budget), hold_fingers=hf, closed_from_hold=True, **kw_bench())
        rec['segments'] = [s[0] for s in segs]
    except Exception as exc:
        rec.update(ok=False, reason='%s: %s' % (type(exc).__name__, str(exc)[:300]))
    rec['wall_s'] = round(time.time() - t0, 1)
    rec['residual'] = getattr(pl.arm, 'last_residual', None)
    return rec


def ablate(out):
    rows = []
    cases = dict(recorded=REC_BASE.copy())
    cases['yaw_to_dock'] = np.concatenate([REC_BASE[:3], [1., 0., 0., 0.]])
    bx = REC_BASE.copy(); bx[0] = DOCK_X
    cases['x_to_dock'] = bx
    by = REC_BASE.copy(); by[1] = DOCK_Y
    cases['y_to_dock'] = by
    cases['dock_all'] = np.asarray(ib.DOCK_BASE, float).copy()
    for name, base in cases.items():
        pl = planner_for(base)
        rec = run_one(pl, T_OF['E'], 'plain')
        rec.update(case=name, base_xyz=[round(float(v), 4) for v in base[:3]], base_yaw_deg=round(yaw_deg(base), 2))
        rows.append(rec); print(name, rec['ok'], rec['reason'], rec['residual'], flush=True)
    Path(out).write_text(json.dumps(rows, indent=1))


DOCK_X, DOCK_Y = float(ib.DOCK_BASE[0]), float(ib.DOCK_BASE[1])


def search(out, method, ik, budget, anchors):
    rows = []
    for an in anchors:
        pl = planner_for(REC_BASE)
        pl.arm.ik_restart = bool(int(ik))
        rec = run_one(pl, T_OF[an], method, budget)
        rec.update(anchor=an, method=method, ik_restart=bool(int(ik)), budget_s=float(budget))
        rows.append(rec); print(an, method, ik, budget, rec['ok'], (rec['reason'] or '')[:110], flush=True)
    Path(out).write_text(json.dumps(rows, indent=1))


if __name__ == '__main__':
    if sys.argv[1] == 'ablate':
        ablate(sys.argv[2])
    else:
        search(sys.argv[2], sys.argv[3], sys.argv[4], float(sys.argv[5]), sys.argv[6].replace(',', ''))
