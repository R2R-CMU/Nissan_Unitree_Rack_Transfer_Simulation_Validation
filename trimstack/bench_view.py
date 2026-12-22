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
LIMIT = 80            # newest bench files listed by default; the full history is listed with all=1
# Part loss rule. Two outcomes, kept apart.
# (a) LOST: the in-hand displacement (part position relative to the hand, in the hand frame, from the first recorded
#     sample) passes LOST_MM in a judged stage before any release stage. LOST_MM = 150 mm was set after looking at
#     the recorded bench data, not before: recorded in-hand shifts that stayed in the hand reach about 85 mm, and the
#     drops seen reach more than 280 mm. The reported t is the moment the displacement first passes LOST_MM.
# (b) SHIFT: the largest displacement (mm) and orientation change (deg) before release, shown whenever it is recorded.
#     For a lost run it is taken up to the first rack contact or the loss, whichever comes first; otherwise up to release.
# End state, separate from (a) and (b): 'ended on the floor' when the final part height is below FLOOR_Z_MM.
# A release stage latches judging off; the release itself is an intended separation of part and hand.
# Correction after review: an earlier draft used a 50 mm threshold and called shifts during retract or insert losses.
LOST_MM = 150.0
FLOOR_Z_MM = 60.0
# Judging is by exclusion, not by a list of names: every stage before a release latch is judged. The latch is set by
# a release stage (release, limp, open out) or by any later stage (retract..., walk posture). A new stage name
# therefore cannot hide a loss. Stand-off stages (step-in, stop hold) and push stages are judged like the rest.
RELEASE_STAGES = ('release', 'limp', 'open out', 'walk posture')
RELEASE_PREFIXES = ('retract',)    # retract and retract-after-push come after the release latch
CHECK_TAG = 'xchk'    # runs whose id contains this are harness or cross-check runs
CHECK_LABEL = 'check run, not counted'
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


def stage_record(d):
    """Stages that actually ran (segments, in order), and planned stages (executed_plan) that did not run."""
    segs = d.get('segments')
    if not isinstance(segs, list):
        return dict(executed=[], planned_not_run=[], recorded=False)
    executed = []
    for sg in segs[:5000]:
        if isinstance(sg, dict) and sg.get('seconds') == 0:
            continue                      # zero-length segments did not run
        name = sg.get('stage') if isinstance(sg, dict) else None
        if isinstance(name, str) and name not in executed and len(executed) < 40:
            executed.append(text(name))
    ex = d.get('executed_plan') if isinstance(d.get('executed_plan'), dict) else {}
    planned = [text(x) for x in (ex.get('stages') or [])[:40] if isinstance(x, str)] if isinstance(ex.get('stages'), list) else []
    return dict(executed=executed, planned_not_run=[x for x in planned if x not in executed], recorded=True)


def standoff_record(d):
    """Stand-off raise, no insertion attempted: walk result and fall time, from the recorded stand-off record."""
    sd = d.get('standoff')
    if not isinstance(sd, dict):
        return None
    walk = sd.get('walk') if isinstance(sd.get('walk'), dict) else {}
    sr = walk.get('skill_result') if isinstance(walk.get('skill_result'), dict) else {}
    stand = d.get('stand') if isinstance(d.get('stand'), dict) else {}
    fall_t = number(stand.get('fall_t'))
    return dict(label='stand-off raise, no insertion attempted', walk_status=text(walk.get('status')),
                walk_reason=text(sr.get('reason')), fall_t=round(fall_t, 2) if fall_t is not None else None)


def fall_record(stand):
    """Stand failure (time and reason when recorded) and the simulator-truth fall threshold time, kept apart."""
    if not isinstance(stand, dict):
        return None
    failure = None
    for key in ('failed', 'stand_fail'):
        f = stand.get(key)
        if isinstance(f, dict):
            ft = number(f.get('t'))
            failure = dict(t=round(ft, 2) if ft is not None else None, reason=text(f.get('reason')))
            break
        if isinstance(f, str) and failure is None and f:
            failure = dict(t=None, reason=text(f))
    fall_t = number(stand.get('fall_t'))
    if failure is None and fall_t is None:
        return None
    return dict(failure=failure, fall_t=round(fall_t, 2) if fall_t is not None else None)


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


def _hand_offset(e):
    """Part position in the hand frame (mm) from one rack_log sample, or None when the fields are missing."""
    try:
        p, h, q = e['part_pos_mm'], e['hand_pos_mm'], e['hand_quat']
        if len(p) != 3 or len(h) != 3 or len(q) != 4:
            return None
        w, x, y, z = [float(v) for v in q]
        n = math.sqrt(w * w + x * x + y * y + z * z)
        if not n or not math.isfinite(n):
            return None
        w, x, y, z = w / n, x / n, y / n, z / n
        dv = [float(p[i]) - float(h[i]) for i in range(3)]
        R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
             [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
             [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        off = [sum(R[j][i] * dv[j] for j in range(3)) for i in range(3)]
        return off if all(math.isfinite(v) for v in off) else None
    except (KeyError, TypeError, ValueError, IndexError, OverflowError):
        return None


def _quat(v):
    try:
        w, x, y, z = [float(c) for c in v]
    except (TypeError, ValueError, OverflowError):
        return None
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not n or not math.isfinite(n):
        return None
    return (w / n, x / n, y / n, z / n)


def _rel_quat(e):
    """Part orientation relative to the hand, conj(hand) * part, as [w,x,y,z]; None when missing."""
    h, p = _quat(e.get('hand_quat') or ()), _quat(e.get('part_quat') or ())
    if h is None or p is None:
        return None
    hw, hx, hy, hz = h[0], -h[1], -h[2], -h[3]
    pw, px, py, pz = p
    return (hw * pw - hx * px - hy * py - hz * pz, hw * px + hx * pw + hy * pz - hz * py,
            hw * py - hx * pz + hy * pw + hz * px, hw * pz + hx * py - hy * px + hz * pw)


def _angle_deg(a, b):
    if a is None or b is None:
        return None
    dot = min(1.0, abs(sum(x * y for x, y in zip(a, b))))
    return math.degrees(2.0 * math.acos(dot))


def _part_loss_raw(d):
    """Derived part outcome from rack_log (evaluation data). An explicit part_lost record takes precedence for the
    loss outcome. Returns the loss state and label, the shift (b), and the end state, each kept separate."""
    explicit = d.get('part_lost')
    exp_lost, exp_t, exp_stage, exp_false, exp_contact = False, None, None, False, None
    if isinstance(explicit, dict):
        exp_contact = number(explicit.get('first_rack_contact'))
        if explicit.get('lost') is True:
            exp_lost, exp_t = True, number(explicit.get('t_lost'))
        elif explicit.get('lost') is False:
            exp_false = True
        elif number(explicit.get('t')) is not None and isinstance(explicit.get('stage'), str):
            exp_lost, exp_t, exp_stage = True, number(explicit['t']), text(explicit['stage'])
    elif explicit is True:
        exp_lost = True
    elif explicit is False:
        exp_false = True
    rl = d.get('rack_log')
    ref = ref_rel = None
    contact, final, released = None, None, False
    pre = []                                  # (t, stage, offset, relative orientation) in judged stages before release
    if isinstance(rl, list):
        for e in rl:
            if not isinstance(e, dict):
                continue
            stage = e.get('stage')
            if stage in RELEASE_STAGES or (isinstance(stage, str) and stage.startswith(RELEASE_PREFIXES)):
                released = True               # latch: an intended release separates part and hand
            pr = e.get('part_rack')
            if contact is None and isinstance(pr, list) and pr and isinstance(pr[0], dict):
                geoms = pr[0].get('geoms') if isinstance(pr[0].get('geoms'), list) else []
                ct = number(e.get('t'))
                contact = dict(t=ct, geoms=[text(g) for g in geoms[:2] if isinstance(g, str)],
                               body=text(pr[0].get('body_part_side')))
            pz = e.get('part_pos_mm')
            final = number(pz[2]) if isinstance(pz, list) and len(pz) == 3 else final
            off = _hand_offset(e)
            if off is None:
                continue
            rel = _rel_quat(e)
            if ref is None:
                ref, ref_rel = off, rel
            if not released and isinstance(stage, str):
                pre.append((number(e.get('t')), text(stage), off, rel))
    if contact is None and exp_contact is not None:
        contact = dict(t=exp_contact, geoms=[], body=None)     # explicit record without rack_log
    end = 'ended on the floor' if final is not None and final < FLOOR_Z_MM else None
    if ref is None:
        if exp_lost:
            state_label = ('Part lost at t = %.2f s' % exp_t) if exp_t is not None else 'Part lost (time not recorded)'
            return dict(state='lost', t=exp_t, stage=exp_stage, source='explicit field', contact=contact,
                        label=state_label + (' during %s' % exp_stage if exp_stage else ''), shift=None,
                        shift_label=None, end=end)
        return dict(state='none_explicit' if exp_false else 'not_recorded', t=None, stage=None,
                    source='explicit field' if exp_false else 'rack_log absent or unusable', contact=contact,
                    label='explicit field reports no loss in its window' if exp_false else 'not recorded',
                    shift=None, shift_label=None, end=end)
    lost = None
    for t, st, off, rel in pre:
        if t is not None and math.dist(off, ref) > LOST_MM:
            lost = (t, st)
            break
    # Shift window: up to the first rack contact or the loss, whichever comes first (lost runs); else to release.
    loss_t = exp_t if exp_lost and exp_t is not None else (lost[0] if lost is not None else None)   # explicit time first
    contact_t = contact.get('t') if contact is not None else None   # raw time: rounding is for display only
    ends = [v for v in (contact_t, loss_t) if v is not None]
    if loss_t is not None or (exp_lost and ends):
        window_end = min(ends) if ends else None
        scope = 'up to first rack contact' if window_end is not None and window_end == contact_t else 'up to the loss'
        window = [x for x in pre if x[0] is not None and window_end is not None and x[0] <= window_end]
    else:
        scope = 'before release'
        window = pre
    shift = None
    if window:
        mm = max(math.dist(off, ref) for _, _, off, _ in window)
        degs = [a for a in (_angle_deg(rel, ref_rel) for _, _, _, rel in window) if a is not None]
        shift = dict(mm=round(mm, 1), deg=round(max(degs), 1) if degs else None, scope=scope)
    shift_label = None
    if shift is not None:
        shift_label = 'Part shifted in the hand: max %s mm / %s deg %s' % (
            shift['mm'], shift['deg'] if shift['deg'] is not None else '?', shift['scope'])
    if exp_lost:
        label = ('Part lost at t = %.2f s' % exp_t) if exp_t is not None else 'Part lost (time not recorded)'
        return dict(state='lost', t=exp_t, stage=exp_stage, source='explicit field', contact=contact,
                    label=label + (' during %s' % exp_stage if exp_stage else ''), shift=shift,
                    shift_label=shift_label, end=end)
    if lost is not None:
        when = 'at t = %.2f s ' % lost[0]
        return dict(state='lost', t=lost[0], stage=lost[1], source='derived from rack_log', contact=contact,
                    label='Part lost %sduring %s' % (when, lost[1]), shift=shift, shift_label=shift_label, end=end)
    if exp_false:
        return dict(state='none_explicit', t=None, stage=None, source='explicit field', contact=contact,
                    label='explicit field reports no loss in its window; derived rule: no loss', shift=shift,
                    shift_label=shift_label, end=end)
    return dict(state='none', t=None, stage=None, source='derived from rack_log', contact=contact,
                label='no loss detected by the rule', shift=shift, shift_label=shift_label, end=end)


def part_loss(d):
    """Part outcome for display: the raw computation with the contact time rounded to 2 dp."""
    out = _part_loss_raw(d)
    c = out.get('contact')
    if isinstance(c, dict) and isinstance(c.get('t'), float):
        out = dict(out, contact=dict(c, t=round(c['t'], 2)))
    return out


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
            stages=stage_record(d)['executed'],
            planned_not_run=stage_record(d)['planned_not_run'],
            standoff=standoff_record(d),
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
            part_loss=part_loss(d),
            check_run=CHECK_LABEL if CHECK_TAG in stem else None,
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

    def rows(self, roots, everything=False):
        """Listing: the newest LIMIT rows, or every row with everything=True. The scan is cached for ttl seconds."""
        with self.lock:
            if self.listing is None or self.clock() - self.at >= self.ttl:
                self.listing = self._scan(roots)
                self.at = self.clock()
            rows = self.listing['all']
            return dict(label=LABEL, oracle_label=ORACLE_LABEL, total=len(rows),
                        runs=rows if everything else rows[:LIMIT])

    def _scan(self, roots):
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
        return dict(all=rows)
