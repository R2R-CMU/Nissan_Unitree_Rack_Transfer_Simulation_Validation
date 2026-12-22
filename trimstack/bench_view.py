"""Read-only listing of placement bench milestone files found in the development stores (TRIM_EXTRA_RUNS).

insert_bench writes one JSON per variant at the store root (milestone-<label>.json, plus an optional
<label>_part_trace.json). These are not run folders, so the run discovery never sees them. This module summarises
only the fields the operator needs, caches one small summary per file, and never writes. Development; gate pending.
"""
import json, math, re, threading, time
from datetime import datetime, timezone
from pathlib import Path

LABEL = 'placement bench (development; not a transfer; gate pending)'
ORACLE_LABEL = 'oracle diagnostic, not policy (uses true part pose)'
FILE = re.compile(r'[A-Za-z0-9_-]{1,65}\.json')
HEAD = 256 * 1024         # bytes read to rule out files that cannot be bench results
HEAD_KEYS = ('"placed"', '"plan_failed"', '"oracle_diagnostic"')
SMALL = 64 * 1024        # files this small are parsed in full
ID = re.compile('[a-zA-Z0-9_-]{1,65}')
LIMIT = 80            # newest bench files listed
TEXT = 200            # longest text field passed through
MAX_ITEMS = 8         # list items passed through (failed list, stages)
MAX_BYTES = 100 * 2**20   # larger files are skipped rather than parsed (real milestone files are about 47 MB)


PATH = re.compile(r'(?<![\w.])/(?:[\w.-]+/)+[\w.-]*|\b[\w.-]*-dev-[\w.-]*')   # absolute paths and development store names


def text(v):
    """Free text, truncated, with absolute and store paths replaced so none reach the operator page."""
    return PATH.sub('<path>', v)[:TEXT] if isinstance(v, str) else None


def number(v):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    try:
        return v if math.isfinite(v) else None
    except OverflowError:
        return None


def texts(v):
    return [text(x) for x in v[:MAX_ITEMS] if isinstance(x, str)] if isinstance(v, list) else []


def estimator_error(d):
    """Evaluation only: engine truth error of the policy estimate, from the grasp estimate or the re-estimate."""
    grasp = d.get('grasp_estimate') if isinstance(d.get('grasp_estimate'), dict) else {}
    re_ = d.get('reestimate') if isinstance(d.get('reestimate'), dict) else {}
    frames = re_.get('frames') if isinstance(re_.get('frames'), list) else []
    last = frames[-1] if frames and isinstance(frames[-1], dict) else {}
    cands = [('grasp estimate', grasp.get('truth_evaluation_only')),
             ('re-estimate', re_.get('truth_evaluation_only')),
             ('re-estimate frame', last.get('truth_evaluation_only'))]
    for source, c in cands:
        if isinstance(c, dict) and (number(c.get('err_mm')) is not None or number(c.get('err_deg')) is not None):
            return dict(source=source, err_mm=number(c.get('err_mm')), err_deg=number(c.get('err_deg')))
    return None


def fall_record(stand):
    """Stand failure (time and reason when recorded) and the simulator-truth fall threshold time, kept apart."""
    if not isinstance(stand, dict):
        return None
    failure = None
    for key in ('failed', 'stand_fail'):
        f = stand.get(key)
        if isinstance(f, dict):
            failure = dict(t=number(f.get('t')), reason=text(f.get('reason')))
            break
        if isinstance(f, str) and failure is None and f:
            failure = dict(t=None, reason=text(f))
    fall_t = number(stand.get('fall_t'))
    if failure is None and fall_t is None:
        return None
    return dict(failure=failure, fall_t=fall_t)


def replan_record(d):
    """Oracle or policy replan outcome: refused (the earlier plan ran on) or used, with the refusal reason."""
    re_ = d.get('reestimate')
    if not isinstance(re_, dict) or not isinstance(re_.get('action'), str):
        return None
    action = re_['action']
    refused = 'refused' in action
    return dict(refused=refused, action=text(action), reason=text(re_.get('replan_reason') or re_.get('reason')) if refused else None)


def is_bench_name(name):
    """Any JSON at a store root except part traces and logs; the content decides the rest."""
    stem = name[:-5] if name.endswith('.json') else name
    return bool(FILE.fullmatch(name)) and not name.endswith('_part_trace.json') and not re.search(r'(^|[-_])log([-_]|$)', stem.lower())


def bench_result(d):
    """Bench result keys: a placement verdict plus a bench-only key, or a plan refusal record."""
    if not isinstance(d, dict) or 'diag_label' in d or d.get('scored') is False:
        return False       # diagnostic instruments are not results and are not listed
    if 'plan_failed' in d:
        return True
    return 'placed' in d and any(k in d for k in ('milestone', 'failed', 'stand', 'oracle_diagnostic'))


def base_error(d):
    """First over-bound base correction from base_comp.log (sensor-estimate wrist correction, mm and deg).
    None when base_comp is not recorded; {'none': True} when no over-bound correction was logged."""
    bc = d.get('base_comp')
    if not isinstance(bc, dict) or not isinstance(bc.get('log'), list):
        return None
    if not bc['log']:
        return None if ('plan_t_s' in bc and bc['plan_t_s'] is None) else dict(none=True)   # no plan: nothing was checked
    e = bc['log'][0]
    if not isinstance(e, list) or len(e) < 4:
        return None
    return dict(none=False, t=number(e[0]), mm=number(e[1]), deg=number(e[2]), capped=e[3] is True,
                note=text(e[4]) if len(e) > 4 else None)


def creep_mm(d):
    """Largest in-hand creep over the last second of a static hold (evaluation only); None when not recorded."""
    stages = d.get('static_hold_stages') if isinstance(d.get('static_hold_stages'), list) else []
    vals = [number(r.get('slip_last1s_creep_mm')) for r in stages if isinstance(r, dict)]
    vals = [v for v in vals if v is not None]
    return max(vals) if vals else None


def head_says_bench(path):
    """Cheap pre-check: a bench result has one of the HEAD_KEYS near the top of the file."""
    with open(path, 'rb') as f:
        head = f.read(HEAD).decode('utf-8', 'replace')
    return any(k in head for k in HEAD_KEYS)


def summarize(path, stem, mtime):
    """One summary row, or None when the file is unreadable, partial, or not a bench result."""
    p = Path(path)
    try:
        size = p.stat().st_size
        if size > MAX_BYTES or (size > SMALL and not head_says_bench(p)):
            return None
        d = json.loads(p.read_text())
    except Exception:
        return None
    if not bench_result(d):
        return None
    oracle = stem.startswith('oracle-replan-') or 'oracle_diagnostic' in d
    try:
        ex = d.get('executed_plan') if isinstance(d.get('executed_plan'), dict) else {}
        plan_failed = text(d.get('plan_failed'))
        placed = d.get('placed') if isinstance(d.get('placed'), bool) else None
        if plan_failed is not None:
            status = 'plan refused'
        elif placed is True:
            status = 'placed'
        elif placed is False:
            status = 'not placed'
        else:
            status = 'unknown'
        plan_source = {True: 'no-truth', False: 'truth-seeded'}.get(d.get('no_truth_plan'), 'not recorded')
        seed = d.get('seed')
        return dict(
            id=stem,
            start=datetime.fromtimestamp(mtime, timezone.utc).isoformat(timespec='milliseconds'),
            slot=text(d.get('slot')) or '?',
            seed=seed if isinstance(seed, int) and not isinstance(seed, bool) else None,
            status=status,
            placed=placed,
            plan_source=plan_source,
            plan_refused=plan_failed,
            stages=texts(ex.get('stages')),
            execution_failure=text(ex.get('failure')),
            failed=texts(d.get('failed')),
            estimator_error=estimator_error(d),
            part_trace=Path(path).with_name(stem + '_part_trace.json').is_file(),
            store='development',
            kind='oracle' if oracle else 'policy',
            label=ORACLE_LABEL if oracle else LABEL,
            replan=replan_record(d),
            fall=fall_record(d.get('stand')),
            raise_s=number((d.get('raise_path') or {}).get('seconds')) if isinstance(d.get('raise_path'), dict) else None,
            creep_mm=creep_mm(d),
            base_error=base_error(d),
        )
    except Exception:
        return None


class Scanner:
    """Caches one summary per file (keyed by path, mtime and size) and the listing for a short time."""

    def __init__(self, ttl=30.0, clock=time.monotonic):
        self.lock = threading.Lock()
        self.files = {}
        self.listing = None
        self.at = -1e9
        self.ttl = ttl
        self.clock = clock

    def rows(self, roots):
        with self.lock:
            if self.listing is not None and self.clock() - self.at < self.ttl:
                return self.listing
            rows, seen, live = [], set(), set()
            for root in roots:
                try:
                    paths = sorted(q for q in Path(root).glob('*.json') if q.is_file())
                except OSError:
                    continue
                for p in paths:
                    if not is_bench_name(p.name) or p.name[:-5] in seen:
                        continue
                    try:
                        st = p.stat()
                    except OSError:
                        continue
                    key = str(p)
                    live.add(key)
                    hit = self.files.get(key)
                    if hit is None or hit[0] != (st.st_mtime_ns, st.st_size):
                        hit = ((st.st_mtime_ns, st.st_size), summarize(p, p.name[:-5], st.st_mtime))
                        self.files[key] = hit
                    if hit[1] is not None and ID.fullmatch(hit[1]['id']):
                        seen.add(p.name[:-5])     # first store holding a valid file wins
                        rows.append(hit[1])
            for key in [k for k in self.files if k not in live]:
                del self.files[key]
            rows.sort(key=lambda r: r['start'], reverse=True)
            self.listing = dict(label=LABEL, oracle_label=ORACLE_LABEL, runs=rows[:LIMIT])
            self.at = self.clock()
            return self.listing
