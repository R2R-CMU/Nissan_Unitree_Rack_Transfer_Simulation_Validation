"""Loaded transfer to D01 for the station (development; gates pending). Files only, no simulator calls.

  * transfer_config: the run configuration, mirroring the CLI call used for the dev reference runs.
  * transfer_env: the child environment, an explicit allowlist. Navigation and dev knobs never pass through.
  * phases: per-phase status read from a run's own state.json and audit.json. Controller records (engine stage log,
    stop reason, policy events) and engine truth (audit.carry fields, evaluation only) are reported apart.
  * summary: counts over a store, for the banner.
"""
import json
import math
from pathlib import Path

DEST = 'D01'
LABEL = 'Loaded transfer to D01 (development)'
BANNER = 'Development; gates pending. MuJoCo simulation only; nothing goes to hardware. Not a scored transfer.'
# Environment set for a transfer child: the dev reference script (dock_lane.sh) plus the placement stage.
KNOBS = {'TRIM_CARRY_QPLAN': '1', 'TRIM_LEFT_HOME': '0', 'TRIM_CARRY_REF': 'hold', 'TRIM_CARRY_LOG': '1', 'TRIM_TRANSFER_PLACE': '1'}
# Station variables the child keeps. Nothing else from the station environment reaches the child.
ENV_BASE = ('PATH', 'HOME', 'USER', 'LANG', 'LC_ALL', 'TMPDIR')
KEEP = ('TRIM_ROOT', 'TRIM_RUNS', 'TRIM_MODELS', 'TRIM_REVISION')
PICK = ('guarded approach', 'close', 'check grip', 'lift', 'withdraw')
HOLD = ('hold for visual check', 'Carry hold', 'hold')
DOCK_STOP = 'docked with part'
DOCK_CLAIM = 'Destination dock ready'
ACTIVE_STATES = ('starting', 'running', 'paused')
ENDED_STATES = ('review', 'stopped')
DEFAULT_XY_M, DEFAULT_YAW_DEG = 0.02, 2.0
PLACE_EVAL = 'No engine truth for placement in this build (placement is controller-side only).'


def _dict(x):
    return x if isinstance(x, dict) else {}


def _read(path, default):
    try:
        value = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default
    return value if isinstance(value, dict) else default


def transfer_slots(inventory):
    """Source slots whose part resolves to D01 and is the single-part experiment (part1). Derived from the Inventory."""
    slots = []
    for slot, part in inventory.available.items():
        try:
            order = inventory.next(slot)
        except ValueError:
            continue
        if part == 'part1' and order['destination'] == DEST:
            slots.append(slot)
    return sorted(slots, key=lambda s: (int(s[1:]) if s[1:].isdigit() else 0, s))


def transfer_config(slot, seed):
    """Engine config with the keys of the CLI call used for the dev reference runs. No walk, no wrist option."""
    return dict(slot=slot, backend='native', seed=int(seed), depth=True, profile='standard', stock=True, walk=False,
                solver='stick', inhand_dock=True, transfer=DEST)


def transfer_env(parent, dest_log):
    """Child environment: an explicit allowlist from the parent, then the explicit transfer knobs."""
    env = {k: parent[k] for k in ENV_BASE if k in parent}
    env.update({k: parent[k] for k in KEEP if k in parent})
    env.update(KNOBS)
    env.update(TRIM_DEST_LOG=str(dest_log), MUJOCO_GL='egl', OMP_NUM_THREADS='1')
    return env


def is_transfer(cfg):
    return isinstance(cfg, dict) and cfg.get('transfer') == DEST


def _within(base, thresholds):
    xy = float(thresholds.get('dock_xy_m', DEFAULT_XY_M))
    yaw = float(thresholds.get('dock_yaw_deg', DEFAULT_YAW_DEG))
    return abs(float(base['x_m'])) <= xy and abs(float(base['y_m'])) <= xy and abs(float(base['yaw_deg'])) <= yaw


def _place_record(carry):
    end = _dict(carry.get('carry_end'))
    if not end:
        policy = carry.get('policy_events')
        for item in policy if isinstance(policy, list) else []:
            if isinstance(item, dict) and isinstance(item.get('carry_end'), dict):
                end = item['carry_end']
    place = _dict(end.get('place')) or None
    events = end.get('events') if isinstance(end.get('events'), list) else []
    lines = [e for e in events if isinstance(e, list) and len(e) == 2 and str(e[1]).startswith('place')]
    walk_started = any(isinstance(e, list) and len(e) == 2 and str(e[1]) == 'carry walk start' for e in events)
    return place, lines, walk_started


LOSS_TOL_MS = 50          # tolerance on the carry window edges, ms (the engine tick is 1 ms)
_LOSS_CACHE = {}          # (audit path, mtime, size) -> part-loss record; the audit is parsed only when it changes


def _int_ms(x):
    return isinstance(x, int) and not isinstance(x, bool) and abs(x) < 10**12


def _finite(x):
    try:
        return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)
    except OverflowError:      # an integer too large for a float
        return False


def _loss(lost, at, note, label=None):
    if label is not None:
        pass
    elif lost is True:
        label = 'Part lost, on the floor at %.2f s' % at if at is not None else 'Part lost (time not recorded)'
    elif lost is False:
        label = 'No part loss recorded'
    else:
        label = 'Part loss not recorded'
    return dict(lost_part=lost, lost_at_s=at, note=note, label=label)


def _audit_loss(path):
    """Part-loss record from one audit.json. Engine truth, carry window only. An unreadable file raises OSError, so that part_loss does not cache it."""
    try:
        a = json.loads(Path(path).read_text())
    except ValueError:
        return _loss('unknown', None, 'audit.json is not valid JSON')
    if not isinstance(a, dict):
        return _loss('unknown', None, 'audit.json is not an object')
    carry = a.get('carry')
    if not isinstance(carry, dict):
        return _loss('unknown', None, 'no carry record in audit.json (not a transfer run)')
    lost = carry.get('lost_part')
    if lost is False:
        floor = carry.get('faults')
        floor = floor.get('part_floor') if isinstance(floor, dict) else None
        if _int_ms(carry.get('ticks')) and carry['ticks'] == 0:
            return _loss('unknown', None, 'the carry never started, so nothing was measured', 'Carry did not start')
        if _int_ms(floor) and floor > 0:
            return _loss('unknown', None, 'lost_part is false, but the part touched the floor', 'Part touched the floor, loss not flagged')
        if not (_int_ms(carry.get('ticks')) and carry['ticks'] > 0 and _int_ms(floor) and floor == 0):
            return _loss('unknown', None, 'lost_part is false, but ticks or part_floor are not usable integers')
        return _loss(False, None, 'audit.carry.lost_part is false, with a measured carry window and no floor contact')
    if lost is not True:
        return _loss('unknown', None, 'audit.carry has no boolean lost_part')
    place, _, _ = _place_record(carry)
    segments = (place or {}).get('segments') or []
    if not isinstance(segments, list):
        # A malformed placement record cannot rule out a deliberate release: the loss is not timed.
        return _loss(True, None, 'audit.carry.lost_part is true; placement record is malformed, time not recorded')
    if 'release' in segments:
        return _loss('unknown', None, 'loss flag is true, but the controller also released the part in this window: a drop and a set-down are not told apart here',
                     'Loss flagged; controller also released the part')
    ff = carry.get('first_fault_tick')
    faults = carry.get('faults')
    sim, ticks = a.get('sim_seconds'), carry.get('ticks')
    # first_fault_tick is the first contact fault of ANY kind (rack, floor, other body, left arm), not the loss tick.
    # A time is shown only when floor contact was the only fault, which is the drop; otherwise it is not recorded.
    floor_only = (isinstance(faults, dict) and all(v == 0 for k, v in faults.items() if k != 'part_floor')
                  and _int_ms(faults.get('part_floor')) and faults['part_floor'] > 0)
    if not floor_only:
        return _loss(True, None, 'audit.carry.lost_part is true; time not recorded (first contact fault was not floor-only, so it is not the loss time)')
    if not _int_ms(ff) or ff < 0:
        return _loss(True, None, 'audit.carry.lost_part is true; no usable first_fault_tick')
    if not (_finite(sim) and 0 < sim < 10**6 and _int_ms(ticks) and ticks > 0):
        return _loss(True, None, 'audit.carry.lost_part is true; carry window cannot be checked, time not recorded')
    start_ms, end_ms = float(sim) * 1000 - ticks, float(sim) * 1000
    if ff < start_ms - LOSS_TOL_MS or ff > end_ms + LOSS_TOL_MS:
        # The flag itself is measured in the carry window only, so it stays; only the time cannot be trusted.
        return _loss(True, None, 'audit.carry.lost_part is true; the first fault tick lies outside the carry window, time not recorded')
    return _loss(True, round(ff / 1000.0, 2), 'time is the first floor contact (audit.carry.first_fault_tick, run clock, ms)')


def part_loss(folder, state=None):
    """Part-loss record of one run: lost_part (True / False / 'unknown'), lost_at_s, note and label.
    Read only, cached by the audit file's mtime and size, and never raises. Runs not yet finished are unknown."""
    try:
        f = Path(folder)
        st = state.get('state') if isinstance(state, dict) else None
        if st in ACTIVE_STATES:
            return _loss('unknown', None, 'run not finished', 'Run not finished')
        path = f / 'audit.json'
        try:
            stat = path.stat()
        except OSError:
            return _loss('unknown', None, 'no audit.json in this run folder')
        key = (str(path), stat.st_mtime_ns, stat.st_size)
        if key not in _LOSS_CACHE:
            if len(_LOSS_CACHE) > 20000:
                _LOSS_CACHE.clear()
            _LOSS_CACHE[key] = _audit_loss(path)
        return dict(_LOSS_CACHE[key])
    except Exception:
        return _loss('unknown', None, 'loss record could not be read')


def phases(folder):
    """Per-phase status of one transfer run, from its own files. Phases that did not occur say 'not reached'."""
    f = Path(folder)
    s = _read(f / 'state.json', {})
    a = _read(f / 'audit.json', {})
    audit_written = (f / 'audit.json').is_file()
    seen = {}
    for e in s.get('events') or []:
        if isinstance(e, dict) and e.get('phase') is not None:
            seen.setdefault(e['phase'], e.get('t'))
    carry = _dict(a.get('carry'))
    ctrl = {}
    for item in carry.get('policy_events') or []:
        c = _dict(item).get('carry')
        if isinstance(c, dict) and c.get('event') is not None:
            ctrl.setdefault(c['event'], c.get('t'))
    place, place_lines, walk_started = _place_record(carry)
    segments = list(place.get('segments') or []) if place else []
    reason = s.get('reason') or a.get('stop') or ''
    state = s.get('state', 'unknown') if s else 'unreadable'
    pending = state in ACTIVE_STATES and not audit_written
    rows = []

    hit = [p for p in PICK if p in seen]
    pick_done = 'lift' in seen or 'withdraw' in seen
    truth_clear = ('audit.clear_and_held: rack cleared and held 500 ms: ' + ('yes' if a['clear_and_held'] else 'no')
                   if 'clear_and_held' in a else ('pending: audit not written yet' if pending else None))
    rows.append(dict(key='pick', label='Pick and extract', status='reached' if pick_done else 'not reached',
                     detail=('Logged stages: ' + ', '.join(hit)) if hit else 'No pick stage in the logged stages.', evaluation=truth_clear))

    hold_hit = [p for p in HOLD if p in seen]
    hold_eval = None
    if a.get('extended_hold') is not None:
        hold_eval = ('audit.retention_screen (engine truth): ' + ('passed' if a.get('retention_screen') else 'failed') +
                     '; audit.grip_drift_mm %s, audit.grip_angle_deg %s' % (a.get('grip_drift_mm'), a.get('grip_angle_deg')))
    rows.append(dict(key='hold', label='Hold', status='reached' if hold_hit else 'not reached',
                     detail=('Logged stages: ' + ', '.join(hold_hit)) if hold_hit else 'No hold stage in the logged stages.', evaluation=hold_eval))

    walk_reached = 'Carry walk' in seen or walk_started
    walk_eval = None
    if carry:
        if _int_ms(carry.get('ticks')) and carry['ticks'] == 0:
            walk_eval = 'carry window not measured (0 ticks)'
        else:
            walk_eval = ('audit.carry, carry window through the stop (engine truth): fall %s; %s; clean carry %s; '
                         'drift within 5 mm / 3 deg %s (max %s mm)') % (
                'yes' if carry.get('fall') else 'no', part_loss(f, s)['label'].lower(),
                'yes' if carry.get('clean_carry') else 'no', 'yes' if carry.get('drift_within_dev_gate') else 'no', carry.get('drift_max_mm'))
    rows.append(dict(key='carry', label='Carry walk', status='reached' if walk_reached else 'not reached',
                     detail=('Logged stage: Carry walk' if 'Carry walk' in seen else 'carry walk start logged' if walk_started else 'No carry walk in the logged stages.'),
                     evaluation=walk_eval))

    claim = reason == DOCK_STOP or DOCK_CLAIM in ctrl
    if claim:
        dock_detail = ("Controller claim: stop reason '%s'" % DOCK_STOP if reason == DOCK_STOP else "Controller claim: event '%s'" % DOCK_CLAIM)
    elif pending:
        dock_detail = 'pending: run has not stopped'
    else:
        dock_detail = 'Controller did not claim a dock.'
    base = _dict(carry.get('base_error'))
    dock_truth = None
    dock_eval = None
    if pending and not carry:
        dock_eval = 'pending: audit not written yet'
    elif base and all(k in base for k in ('x_m', 'y_m', 'yaw_deg')):
        thr = _dict(carry.get('dev_thresholds'))
        dock_truth = _within(base, thr)
        dock_eval = ('audit.carry.base_error at stop (engine truth): x %s m, y %s m, yaw %s deg; within 2 cm and 2 deg: %s' % (
            base['x_m'], base['y_m'], base['yaw_deg'], 'yes' if dock_truth else 'no'))
        if 'corridor_dev_ok' in carry:
            dock_eval += '; audit.carry.corridor_dev_ok (checked only when stop reason is docked with part): ' + ('yes' if carry['corridor_dev_ok'] else 'no')
    rows.append(dict(key='dock', label='Dock (controller claim)', status='reached' if claim else 'not reached',
                     detail=dock_detail, evaluation=dock_eval))

    st = _dict(place.get('status')) if place else {}
    log = '; '.join(' '.join(str(x) for x in e) for e in place_lines[:3])
    if segments:
        place_detail = 'Controller placement segments ran: ' + ', '.join(segments)
    elif st:
        place_detail = 'Controller: not placed: ' + str(st.get('reason') or 'no reason logged')
    else:
        place_detail = 'No placement record in this run.'
    if log:
        place_detail += '. Controller log: ' + log
    rows.append(dict(key='place', label='Place (controller)', status='reached' if segments else 'not reached',
                     detail=place_detail, evaluation=PLACE_EVAL))

    released = 'release' in segments
    rows.append(dict(key='release', label='Release (controller)', status='reached' if released else 'not reached',
                     detail='Controller release segment ran.' if released else 'No controller release segment in this run.', evaluation=PLACE_EVAL))

    last = [r['label'] for r in rows if r['status'] == 'reached']
    if state == 'unreadable':
        kind = 'unreadable run folder (state.json missing or invalid)'
    elif state in ACTIVE_STATES:
        kind = 'no final result (run active, or interrupted before it finished)'
    elif state == 'error':
        kind = 'run error (not a transfer outcome)'
    else:
        kind = 'run ended'
    return dict(phases=rows, state=state, kind=kind, reason=reason, last_reached=last[-1] if last else None,
                dock_claim=claim, dock_truth=dock_truth, corridor_ok=bool(carry.get('corridor_dev_ok')) if 'corridor_dev_ok' in carry else False,
                placed=bool(segments), released=released, slot=_dict(s.get('order')).get('source'))


def summary(folders):
    """Counts over transfer runs in the given folders, for the banner. Characterisation runs (config 'char') are excluded."""
    out = dict(runs=0, ended=0, no_result=0, run_error=0, unreadable=0, characterisation=0, dock_claim=0, dock_truth=0,
               corridor_ok=0, placed=0, released=0, flagged=0, slots={})
    for folder in folders:
        try:
            cfg = _read(Path(folder) / 'config.json', {})
            if not is_transfer(cfg):
                continue
            if 'char' in cfg:
                out['characterisation'] += 1
                continue
            p = phases(folder)
        except Exception:
            out['unreadable'] += 1
            continue
        if p['state'] == 'unreadable':
            out['unreadable'] += 1
            continue
        out['runs'] += 1
        out['ended'] += p['state'] in ENDED_STATES
        out['no_result'] += p['state'] in ACTIVE_STATES
        out['run_error'] += p['state'] == 'error'
        out['dock_claim'] += p['dock_claim']
        out['dock_truth'] += bool(p['dock_truth'])
        out['corridor_ok'] += p['corridor_ok']
        out['placed'] += p['placed']
        out['released'] += p['released']
        out['flagged'] += cfg.get('inhand_dock') is True and cfg.get('solver') == 'stick'
        if p['slot']:
            out['slots'][str(p['slot'])] = out['slots'].get(str(p['slot']), 0) + 1
    return out


def summary_text(s):
    if not s['runs']:
        return 'No loaded transfer runs in the development store.'
    slots = ', '.join('%s (%d runs)' % (k, v) for k, v in sorted(s['slots'].items(), key=lambda kv: (int(kv[0][1:]) if kv[0][1:].isdigit() else 0, kv[0])))
    return ("All D01 dev transfer runs, mixed code/configs (development store, read only): %d runs (%d ended with a result, "
            "%d with no final result, %d run errors; %d unreadable; %d characterisation runs excluded). "
            "Controller dock claim (stop reason 'docked with part' or 'Destination dock ready' event): %d runs. "
            "Engine truth: base within 2 cm and 2 deg at stop (audit.carry.base_error): %d runs; "
            "audit.carry.corridor_dev_ok holds on %d runs. "
            "A dock claim is not confirmed by evaluation truth unless the base is within 2 cm and 2 deg of the dock. "
            "Controller placement segments ran on %d runs; release segment on %d. "
            "Runs with recorded flags inhand_dock and solver stick: %d. "
            "The dock_lane env flags (TRIM_CARRY_QPLAN and related) are not recorded in run configs, so the station-mode subset is not identifiable. "
            "Slots: %s.") % (
        s['runs'], s['ended'], s['no_result'], s['run_error'], s['unreadable'], s['characterisation'],
        s['dock_claim'], s['dock_truth'], s['corridor_ok'], s['placed'], s['released'], s['flagged'], slots)
