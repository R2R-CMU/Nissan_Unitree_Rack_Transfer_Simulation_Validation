"""Offline replay of one recorded planner call (dev flag plan_dump, NOTES 55.19). Reads one 'pick' line written by
ShelfRegrasp (its buffered Pick records), rebuilds the Pick inputs from the record and the candidate file, calls Pick
once and compares the candidate, the refusals, the error (if any) and the robot-part clearance of the call with the record.
Usage: python -m trimstack.plan_replay RECORDS.jsonl CANDIDATES.json ROOT --seq N [--clearance]
CANDIDATES.json is the bank or the library file (a JSON object with a 'candidates' list). Nothing here feeds back."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

from .motion import Pick, Unreachable
from .policy import cad_path
from .shelf_regrasp import PART_CLEAR_M, PartClearance, options_digest

CLEARANCE_TOL_M = 1e-4   # 0.1 mm


def read_records(path, kind='pick'):
    out = []
    for line in Path(path).read_text().splitlines():
        if line.strip():
            rec = json.loads(line)
            if kind is None or rec.get('kind') == kind:
                out.append(rec)
    return out


def pick_inputs(rec, cands):
    """Pick arguments rebuilt from one record. Refuses options that do not hash to the record's options_sha."""
    by_id = {c['id']: c for c in cands}
    missing = [i for i in rec['options'] if i not in by_id]
    if missing:
        raise ValueError('record options missing from the candidate file: %s' % missing[:3])
    options = [by_id[i] for i in rec['options']]
    if options_digest(options) != rec['options_sha']:
        raise ValueError('candidate file does not match the record (planner-read fields differ)')
    T = np.asarray(rec['estimate'], float)
    q = np.asarray(rec['q'], float)
    kw = dict(rec['settings'])
    if kw.get('entry_offset_m') is not None:
        kw['entry_offset_m'] = np.asarray(kw['entry_offset_m'], float)
    return T, q, options, kw


def refusal_list(rejected):
    return [(r.get('id'), str(r.get('reason'))[:160]) for r in rejected]


def replay(rec, cands, root, slot=None, pick_fn=Pick, clearance_fn=None):
    """Calls Pick once on the recorded inputs. A record with an error must raise the same error.
    With clearance_fn, the clearance of the call is compared with the record's clearance_m (0.1 mm)."""
    T, q, options, kw = pick_inputs(rec, cands)
    out = dict(seq=rec.get('seq'), clearance_compared=False)
    try:
        pick = pick_fn(root, slot or rec['slot'], T, options, start=q, **kw)
    except (Unreachable, ValueError) as exc:
        got = str(exc)[:160]
        out.update(error=got, recorded_error=rec.get('error'), match_error=got == rec.get('error'))
        out['match'] = out['match_error']
        return out
    out['match_error'] = rec.get('error') is None
    cand = pick.candidate.get('id') if pick.candidate is not None else None
    refusals = refusal_list(pick.rejected)
    out.update(candidate=cand, recorded_candidate=rec['chosen'], match_candidate=cand == rec['chosen'],
               refusals=refusals, match_refusals=refusals == [(r['id'], r['reason']) for r in rec['refusals']])
    if clearance_fn is not None:
        if pick.candidate is None or rec.get('clearance_m') is None:
            out['clearance_reason'] = 'no clearance recorded for this call' if pick.candidate is not None else 'no candidate'
        else:
            got = float(clearance_fn(pick, T))
            out.update(clearance_compared=True, clearance_m=got, recorded_clearance_m=rec['clearance_m'],
                       match_clearance=abs(got - rec['clearance_m']) <= CLEARANCE_TOL_M)
    out['match'] = all(v for k, v in out.items() if k.startswith('match_'))
    return out


def default_clearance(root, slot):
    """Robot-part clearance of a replayed Pick at the recorded estimate (the query the policy's plan check makes)."""
    def fn(pick, T):
        # the same query and stop as the policy's plan check (ShelfRegrasp._plan_clear)
        dist, _where = PartClearance(pick.arm, cad_path(root, slot)).margin(pick, T, stop_below=PART_CLEAR_M)
        return dist
    return fn


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('records')
    ap.add_argument('candidates')
    ap.add_argument('root')
    ap.add_argument('--seq', type=int, required=True, help='seq of the pick record to replay')
    ap.add_argument('--clearance', action='store_true', help='also compare the clearance of this call')
    a = ap.parse_args(argv)
    recs = [r for r in read_records(a.records) if r.get('seq') == a.seq]
    if len(recs) != 1:
        print('no unique pick record with seq %d' % a.seq, file=sys.stderr)
        return 2
    rec = recs[0]
    cands = json.loads(Path(a.candidates).read_text())['candidates']
    try:
        out = replay(rec, cands, a.root, clearance_fn=default_clearance(a.root, rec['slot']) if a.clearance else None)
    except ValueError as exc:   # options missing from the file, or a candidate file that does not match the record
        print('refused: %s' % exc, file=sys.stderr)
        return 4
    print(json.dumps(out, indent=1, sort_keys=True))
    if not out['match']:
        return 1
    if a.clearance and not out['clearance_compared']:
        return 3   # asked for a clearance comparison that was not possible
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
