"""Regrasp bank from the library sampler, selection by a fixed rule (development; simulation only).

Rule (validation/december/extract_p23/NOTES.md §50h, step numbers as there):
1. Generator: the library sampler's raw draws (`grasps._sample_ensemble`, search programme `grasps.SEARCH`) with the
   region window (default (-0.028, 0.0) m), on the part bench at the slot with setback 0.006 - d1; then the library's
   own geometry (`grasps._geometry`: contact review, self-crossing, rack, wrist moment, closure variants). No
   `_prioritize` cap and no bench draws.
2. One closure variant per base grasp: the higher generator quality (the raw `quality` of the sampler, identical for
   every variant of a base), then the larger digit clearance (`sampled_digit_lower_mm`), then the identifier.
3. Admission: the planner's own-approach IK at the dock stance (0, 0, 0) for the regrasp pose at d1. The settled pose
   at d1 comes from `stance_probe.settled_world`; the check is `window_screen.ik_check` with the planner's two seeds,
   as in `stance_probe.py` (regrasp `own_approach`). A part that falls at d1, or an unusable candidate, fails. No
   other threshold. A base whose chosen variant fails is out; there is no fallback to a sibling variant.
4. Ranking: generator quality, descending; ties by identifier.
5. Bank: the admitted candidates in that order, each with d1_m. No cap, no bench, no hand edit, no reference to any
   identifier. `validated` is False for every candidate (no bench ran), as `grasps.rank` requires the key.

Feasibility is left to the policy's own runtime planning (the bank is ranked, not forced).

CLI: python -m trimstack.grasp_bank ROOT PART SLOT OUT.json [--d1 0.36] [--region=LO,HI]  (use = for a negative LO)
"""
import argparse
import hashlib
import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from . import grasps as G

EXTRACT = Path(__file__).resolve().parents[1] / 'validation' / 'december' / 'extract_p23'
DEFAULT_REGION = (-0.028, 0.0)
DEFAULT_D1 = 0.36


def base_id(cid):
    return re.sub(r'-c\d+$', '', cid)


def choose(variants):
    """One variant of a base: higher generator quality, then larger digit clearance, then identifier."""
    return min(variants, key=lambda c: (-c['quality'], -c.get('sampled_digit_lower_mm', 0.0), c['id']))


def group(geometry):
    """Closure variants by base grasp, in first-seen order."""
    out = {}
    for c in geometry:
        out.setdefault(base_id(c['id']), []).append(c)
    return out


def _ik_tools(root, slot):
    """stance_probe's settled pose and window_screen's IK check, unmodified (single source of truth)."""
    root = Path(root)
    for p in (str(EXTRACT), str(EXTRACT.parents[2])):
        if p not in sys.path:
            sys.path.insert(0, p)
    import stance_probe as SP
    from window_screen import ik_check
    from trimstack.motion import _Arm, _layout, dock_qpos
    if Path(SP.ROOT).resolve() != Path(root).resolve():
        raise ValueError('stance_probe ROOT differs from the bank root (set TRIM_ROOT to the same root)')
    arm = _Arm(root)
    start = dock_qpos(root, slot)
    other = start.copy()
    other[36:43] = _layout(Path(root))[0][slot]['qpos_at_target'][36:43]
    return SP.settled_world, ik_check, arm, start, other


def admit_ik(root, part, slot, d1, chosen, tools=None):
    """Step 3. Returns {base: (passed, reason)} for each chosen variant (reason None when passed)."""
    settled_world, ik_check, arm, start, other = tools or _ik_tools(root, slot)
    T, tilt, drop = settled_world(part, slot, d1)
    result = {}
    for c in chosen:
        if T is None:
            result[base_id(c['id'])] = (False, 'part falls at d1')
            continue
        try:
            H = T @ np.asarray(c['T_part_hand'], float)
            Hp = T @ np.asarray(c['T_part_pregrasp'], float)
            why = ik_check(arm, start, other, Hp, H, arm.fingers_q(c['open']), arm.fingers_q(c['close']))
        except (ValueError, KeyError) as e:
            why = f'candidate not usable: {e}'[:70]
        result[base_id(c['id'])] = (why is None, why)
    return result, dict(tilt_deg=None if tilt is None else round(float(tilt), 3),
                        drop_mm=None if drop is None else round(float(drop), 3))


def revision(root_dir):
    """Git revision of the code tree plus a digest of the files this builder reads."""
    try:
        head = subprocess.check_output(['git', '-C', str(root_dir), 'rev-parse', 'HEAD'], text=True).strip()
        dirty = bool(subprocess.check_output(['git', '-C', str(root_dir), 'status', '--porcelain', '--',
                                              'trimstack'], text=True).strip())
    except (OSError, subprocess.CalledProcessError):
        head, dirty = 'unknown', None
    files = {n: hashlib.sha256(p.read_bytes()).hexdigest()[:12]
             for n, p in [(n, Path(__file__).with_name(n)) for n in ('grasps.py', 'grasp_bank.py', 'grasp_bench.py',
                                                                    'motion.py', 'grasp_window.py')]
                          + [(n, EXTRACT / n) for n in ('stance_probe.py', 'window_screen.py')]}
    return dict(head=head, trimstack_dirty=dirty, file_sha12=files)


def build(root, part, slot, out, d1=DEFAULT_D1, region=DEFAULT_REGION, argv=None):
    root = Path(root)
    if not re.fullmatch('[A-Za-z0-9_-]+', part):
        raise ValueError('invalid part id')
    if Path(out).exists():
        raise FileExistsError('output exists; choose a fresh path')
    if not Path(out).parent.is_dir():
        raise FileNotFoundError('output folder does not exist')
    tools = _ik_tools(root, slot)   # fails before any sampling if the admission tools do not load
    setback = 0.006 - d1
    spec = {'source_slot': slot, 'setback_m': setback}
    from .grasp_bench import Bench
    b = Bench(root, part, spec=spec)
    raw, reasons = G._sample_ensemble(b, G.SEARCH, region)
    geometry, rejects = G._geometry(b, raw, spec)
    groups = group(geometry)
    chosen = {k: choose(v) for k, v in groups.items()}
    ik, pose = admit_ik(root, part, slot, d1, list(chosen.values()), tools=tools)
    rows = []
    for k, variants in groups.items():
        c = chosen[k]
        passed, why = ik[k]
        rows.append(dict(base=k, variants=[dict(id=v['id'], quality=round(v['quality'], 6),
                                                digit_lower_mm=v.get('sampled_digit_lower_mm'),
                                                rack_lower_mm=v.get('sampled_rack_lower_mm'))
                                           for v in variants],
                         chosen=c['id'], quality=c['quality'], digit_lower_mm=c.get('sampled_digit_lower_mm'),
                         ik_pass=passed, ik_reason=why))
    admitted = [dict(chosen[r['base']], part_id=part, d1_m=d1, validated=False)
                for r in rows if r['ik_pass']]
    admitted.sort(key=lambda c: (-c['quality'], c['id']))
    for i, c in enumerate(admitted):
        for r in rows:
            if r['base'] == base_id(c['id']):
                r['rank'] = i + 1
    rows.sort(key=lambda r: (-r['quality'], r['base']))
    record = dict(
        root=str(root), argv=argv, part=part, slot=slot, d1_m=d1, setback_m=setback, region=list(region),
        programme=[list(p) for p in G.SEARCH], raw_draws=len(raw), raw_reasons=dict(reasons),
        geometry_variants=len(geometry), geometry_rejections=dict(Counter(r['reason'] for r in rejects)),
        bases=len(groups), settled_at_d1=pose, ik_pass=sum(1 for r in rows if r['ik_pass']),
        admitted=len(admitted), revision=revision(Path(__file__).resolve().parents[1]),
        selection='quality (raw sampler), then digit clearance, then id; admission by dock IK; no cap; no bench')
    Path(out).write_text(json.dumps({'part_id': part, 'slot': slot, 'd1_m': d1, 'provenance': record,
                                     'table': rows, 'candidates': admitted}, indent=1, default=float) + '\n')
    return record


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root')
    ap.add_argument('part')
    ap.add_argument('slot')
    ap.add_argument('out')
    ap.add_argument('--d1', type=float, default=DEFAULT_D1)
    ap.add_argument('--region', default='%g,%g' % DEFAULT_REGION)
    a = ap.parse_args(argv)
    lo, hi = (float(x) for x in a.region.split(','))
    rec = build(a.root, a.part, a.slot, a.out, a.d1, (lo, hi), argv=sys.argv if argv is None else ['grasp_bank'] + list(argv))
    print(json.dumps({k: rec[k] for k in ('bases', 'geometry_variants', 'ik_pass', 'admitted', 'settled_at_d1')}))


if __name__ == '__main__':
    main()
