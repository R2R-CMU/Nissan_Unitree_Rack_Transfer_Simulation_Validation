"""Loaded transfer to D01 for the station (development; gates pending). Files only, no simulator calls.

Three things live here so they can be tested without MuJoCo:
  * the run configuration, which mirrors the CLI call used for the dev reference runs (engine main, --transfer D01 --inhand-dock);
  * the child environment, an allowlist so no navigation or dev knob from the station process leaks into a transfer run;
  * the per-phase view, read from a run's own state.json and audit.json. Controller claims (engine log, stop reason,
    policy events) and engine truth (audit.carry, evaluation only) are reported in separate fields and never merged.
"""
import json
from pathlib import Path

DEST = 'D01'
LABEL = 'Loaded transfer to D01 (development)'
BANNER = 'Development; gates pending. MuJoCo simulation only; nothing goes to hardware. Not a scored transfer.'
# Environment set for a transfer child, as in the dev reference script (dock_lane.sh) plus the placement stage.
KNOBS = {'TRIM_CARRY_QPLAN': '1', 'TRIM_LEFT_HOME': '0', 'TRIM_CARRY_REF': 'hold', 'TRIM_CARRY_LOG': '1', 'TRIM_TRANSFER_PLACE': '1'}
# Station variables the child keeps. Every other TRIM_* and NAV* variable is dropped, so no navigation experiment flag can reach it.
KEEP = ('TRIM_ROOT', 'TRIM_RUNS', 'TRIM_MODELS', 'TRIM_REVISION')
PICK = ('guarded approach', 'close', 'check grip', 'lift', 'withdraw')
HOLD = ('hold for visual check', 'Carry hold', 'hold')
WALK = ('Carry posture', 'Carry walk')
DOCK_STOP = 'docked with part'
DOCK_CLAIM = 'Destination dock ready'
ACTIVE_STATES = ('starting', 'running', 'paused')
ENDED_STATES = ('review', 'stopped')


def _read(path, default):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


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
    return sorted(slots, key=lambda s: int(s[1:]))


def transfer_config(slot, seed):
    """Engine config for one loaded transfer. Same keys as the CLI call used for the dev reference runs; no walk, no wrist option."""
    return dict(slot=slot, backend='native', seed=int(seed), depth=True, profile='standard', stock=True, walk=False,
                solver='stick', inhand_dock=True, transfer=DEST)


def transfer_env(parent, dest_log):
    """Child environment: non-TRIM, non-NAV variables from the parent, the KEEP set, then the explicit transfer knobs."""
    env = {k: v for k, v in parent.items() if not (k.startswith('TRIM_') or k.startswith('NAV'))}
    env.update({k: parent[k] for k in KEEP if k in parent})
    env.update(KNOBS)
    env.update(TRIM_DEST_LOG=str(dest_log), MUJOCO_GL='egl', OMP_NUM_THREADS='1')
    return env


def is_transfer(cfg):
    return isinstance(cfg, dict) and cfg.get('transfer') == DEST


def _place_record(carry):
    end = carry.get('carry_end')
    if not isinstance(end, dict):
        ends = [i.get('carry_end') for i in carry.get('policy_events') or [] if isinstance(i, dict) and isinstance(i.get('carry_end'), dict)]
        end = ends[-1] if ends else {}
    place = end.get('place') if isinstance(end.get('place'), dict) else None
    lines = [e for e in end.get('events') or [] if isinstance(e, list) and len(e) == 2 and str(e[1]).startswith('place')]
    return place, lines


def phases(folder):
    """Per-phase status of one transfer run, from its own files. Phases that did not occur say 'not reached'."""
    f = Path(folder)
    s = _read(f / 'state.json', {})
    a = _read(f / 'audit.json', {})
    seen = {}
    for e in s.get('events') or []:
        if isinstance(e, dict) and e.get('phase') is not None:
            seen.setdefault(e['phase'], e.get('t'))
    carry = a.get('carry') if isinstance(a.get('carry'), dict) else {}
    ctrl = {}
    for item in carry.get('policy_events') or []:
        c = item.get('carry') if isinstance(item, dict) else None
        if isinstance(c, dict) and c.get('event') is not None:
            ctrl.setdefault(c['event'], c.get('t'))
    place, place_lines = _place_record(carry)
    segments = list(place.get('segments') or []) if place else []
    reason = s.get('reason') or a.get('stop') or ''
    rows = []

    hit = [p for p in PICK if p in seen]
    pick_done = 'lift' in seen or 'withdraw' in seen
    truth_clear = None if 'clear_and_held' not in a else ('rack cleared and held 500 ms: ' + ('yes' if a['clear_and_held'] else 'no'))
    rows.append(dict(key='pick', label='Pick and extract', status='reached' if pick_done else 'not reached',
                     detail=('Engine phases: ' + ', '.join(hit)) if hit else 'No pick phase in the engine log.', evaluation=truth_clear))

    hold_hit = [p for p in HOLD if p in seen]
    hold_eval = None
    if a.get('extended_hold') is not None:
        hold_eval = ('retention screen ' + ('passed' if a.get('retention_screen') else 'failed') +
                     '; grip drift %s mm, angle %s deg' % (a.get('grip_drift_mm'), a.get('grip_angle_deg')))
    rows.append(dict(key='hold', label='Hold', status='reached' if hold_hit else 'not reached',
                     detail=('Engine phases: ' + ', '.join(hold_hit)) if hold_hit else 'No hold phase in the engine log.', evaluation=hold_eval))

    walk_hit = [p for p in WALK if p in seen] + [e for e in ('carry posture start', 'carry walk start') if e in ctrl]
    walk_eval = None
    if carry:
        walk_eval = ('fall %s; part lost %s; clean carry %s; drift within 5 mm / 3 deg %s (max %s mm)' % (
            'yes' if carry.get('fall') else 'no', 'yes' if carry.get('lost_part') else 'no',
            'yes' if carry.get('clean_carry') else 'no', 'yes' if carry.get('drift_within_dev_gate') else 'no', carry.get('drift_max_mm')))
    rows.append(dict(key='carry', label='Carry walk', status='reached' if walk_hit else 'not reached',
                     detail=('Engine phases: ' + ', '.join(walk_hit)) if walk_hit else 'No carry phase in the engine log.', evaluation=walk_eval))

    claim = reason == DOCK_STOP or DOCK_CLAIM in ctrl
    dock_detail = ("Controller stop reason '%s'" % DOCK_STOP if reason == DOCK_STOP else
                   "Controller event '%s'" % DOCK_CLAIM if DOCK_CLAIM in ctrl else 'Controller did not report a dock.')
    dock_eval = None
    if 'corridor_dev_ok' in carry:
        b = carry.get('base_error') or {}
        dock_eval = ('audit.carry.corridor_dev_ok (engine truth): base within 2 cm and 2 deg of the dock: ' + ('yes' if carry.get('corridor_dev_ok') else 'no') +
                     ' (x %s m, y %s m, yaw %s deg)' % (b.get('x_m'), b.get('y_m'), b.get('yaw_deg')))
    rows.append(dict(key='dock', label='Dock (controller claim)', status='reached' if claim else 'not reached',
                     detail=dock_detail, evaluation=dock_eval))

    st = place.get('status') if place and isinstance(place.get('status'), dict) else None
    if segments:
        place_detail, place_status = 'Segments run: ' + ', '.join(segments), 'reached'
    elif st:
        place_detail, place_status = 'Not placed: ' + str(st.get('reason') or 'no reason logged'), 'not reached'
    else:
        place_detail, place_status = 'No placement record in this run.', 'not reached'
    rows.append(dict(key='place', label='Place', status=place_status, detail=place_detail,
                     evaluation=('; '.join(' '.join(map(str, e)) for e in place_lines[:4]) or None)))

    released = 'release' in segments
    rows.append(dict(key='release', label='Release', status='reached' if released else 'not reached',
                     detail='Release segment ran.' if released else 'No release segment in the placement record.', evaluation=None))

    last = [r['label'] for r in rows if r['status'] == 'reached']
    state = s.get('state', 'unknown') if s else 'unreadable'
    if state == 'unreadable':
        kind = 'unreadable run folder (state.json missing or invalid)'
    elif state in ACTIVE_STATES:
        kind = 'no final result (run active, or interrupted before it finished)'
    elif state == 'error':
        kind = 'run error (not a transfer outcome)'
    else:
        kind = 'run ended'
    return dict(phases=rows, state=state, kind=kind, reason=reason, last_reached=last[-1] if last else None,
                dock_claim=claim, dock_truth=bool(carry.get('corridor_dev_ok')) if 'corridor_dev_ok' in carry else None,
                placed=bool(segments), released=released, slot=(s.get('order') or {}).get('source') if isinstance(s.get('order'), dict) else None)


def summary(folders):
    """Counts over transfer runs in the given folders, for the banner. Each count is read from the run files."""
    out = dict(runs=0, ended=0, no_result=0, run_error=0, unreadable=0, dock_claim=0, dock_truth=0, placed=0, released=0, slots={})
    for folder in folders:
        try:
            if not is_transfer(_read(Path(folder) / 'config.json', {})):
                continue
            p = phases(folder)
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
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
        out['placed'] += p['placed']
        out['released'] += p['released']
        if p['slot']:
            out['slots'][p['slot']] = out['slots'].get(p['slot'], 0) + 1
    return out


def summary_text(s):
    if not s['runs']:
        return 'No loaded transfer runs in the development store.'
    slots = ', '.join('%s (%d runs)' % (k, v) for k, v in sorted(s['slots'].items(), key=lambda kv: int(kv[0][1:])))
    unreadable = (' %d run folders could not be read.' % s['unreadable']) if s.get('unreadable') else ''
    return ('All D01 dev transfer runs, mixed code/configs (development store, read only): %d runs (%d ended with a result, '
            '%d with no final result, %d run errors).%s '
            "The controller reported 'docked with part' on %d runs. That claim is not confirmed by evaluation truth: "
            'audit.carry.corridor_dev_ok (base within 2 cm and 2 deg of the dock) holds on %d runs. '
            'Placement record on %d runs; release on %d. Slots: %s. '
            'Subset matching the station mode (dock_lane env flags): not available, because run configs do not record env.') % (
        s['runs'], s['ended'], s['no_result'], s['run_error'], unreadable, s['dock_claim'], s['dock_truth'], s['placed'], s['released'], slots)
