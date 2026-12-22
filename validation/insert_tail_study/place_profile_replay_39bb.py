"""NOTES 39bb offline replay: planner-only accept or refuse of recorded place-begin inputs through the engine entry point
transfer_place.plan_insert, with the profile off (engine defaults) or on (TRIM_PLACE_PROFILE=bench-ms, set in the environment
before this process starts). No simulator, no truth. Usage: place_profile_replay_39bb.py OUT.json LABEL

Inputs: place_tolerance_inputs.json (anchor E: the in-hand estimate of the run hh-r2 at its gate pass; base and plan posture as
recorded there) and anchor F (the align-hold fused estimate, estimator_study_align_20261221.json, as NOTES 39aw). Both reuse
the study's loaders. Anchor N (library nominal) is included as a control."""
import json, os, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
import numpy as np
from trimstack import transfer_place as tp, insert_bench as ib

# loaders copied from place_tolerance_study.py (importing that module would pin the study flag set, NOTES 39az)
INPUTS = HERE / 'place_tolerance_inputs.json'
ALIGN_RECORDS = HERE / 'estimator_study_align_20261221.json'
ALIGN_INSTANTS = ('align_hold t=7.451', 'align_hold t=7.551', 'align_hold t=7.651')
def load_inputs(path=INPUTS):
    d = json.loads(Path(path).read_text())
    cand = d['candidate']
    return dict(base=np.asarray(d['base'], float), plan_joints=np.asarray(d['plan_joints'], float),
                order=np.asarray(d['order'], int), candidate=cand, T_E=np.asarray(d['T_wrist_part'], float),
                T_N=np.linalg.inv(np.asarray(d['T_part_hand'], float)))


def fused_align_estimate(path=ALIGN_RECORDS, labels=ALIGN_INSTANTS):
    """Fused in-hand estimate (NOTES 39aw, anchor F): for each align-hold instant the first accepted draw (file order) gives
    its wrist-frame part pose (first pass, else second pass); the poses are fused by mean translation and chordal mean
    rotation. Policy-side estimates only (no truth fields are read)."""
    from scipy.spatial.transform import Rotation as _R
    recs = json.loads(Path(path).read_text())['records']
    Ts = []
    for lab in labels:
        cand = None
        for r in recs:
            if r.get('label') != lab:
                continue
            if r.get('ok') and r.get('T'):
                cand = np.asarray(r['T'], float); break
            p2 = r.get('pass2')
            if isinstance(p2, dict) and p2.get('ok') and p2.get('T'):
                cand = np.asarray(p2['T'], float); break
        if cand is None:
            raise ValueError('no accepted draw at %s' % lab)
        Ts.append(cand)
    T = np.eye(4)
    T[:3, 3] = np.mean([x[:3, 3] for x in Ts], axis=0)
    T[:3, :3] = _R.from_matrix([x[:3, :3] for x in Ts]).mean().as_matrix()
    return T


def main(out, label, base_kind='recorded'):
    if out.startswith('-'):
        sys.exit('OUT must be a file path, not an option')
    inp = load_inputs()
    base = inp['base'] if base_kind == 'recorded' else np.asarray(ib.DOCK_BASE, float)   # 'dock': control, NOTES 39az origin base
    cases = dict(E=(inp['T_E'], base), F=(fused_align_estimate(), base), N=(inp['T_N'], base))
    rows = []
    for an, (T, base) in cases.items():
        t0 = time.time()
        rec = dict(anchor=an, profile=tp.PLACE_PROFILE or 'off', inputs='reconstructed from recorded study inputs; base as given by base_kind')
        try:
            segs, rep = tp.plan_insert(ib.ROOT, base, T, inp['plan_joints'], inp['candidate'], inp['order'], dest_slot='D01',
                                       part_id='part1')
            rec.update(accepted=True, segments=[s[0] for s in segs], seconds=round(sum(float(s[1]) for s in segs), 2),
                       place_profile=rep.get('place_profile'), reason=None)
        except Exception as exc:
            rec.update(accepted=False, reason='%s: %s' % (type(exc).__name__, str(exc)[:240]), place_profile=None)
        rec['wall_s'] = round(time.time() - t0, 1)
        rows.append(rec)
        print(an, rec['accepted'], (rec.get('reason') or '')[:100], flush=True)
    Path(out).write_text(json.dumps(dict(label=label, rows=rows), indent=1))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else 'recorded')
