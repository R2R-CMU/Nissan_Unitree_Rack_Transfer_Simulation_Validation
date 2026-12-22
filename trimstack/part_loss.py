"""Part-loss and rack-contact evidence for the bench (NOTES 39bj).

Policy-available signals only for the monitor: the finger command error (target minus sensed, rad).
Everything else here is EVALUATION (truth labels); it is never a policy input.

- first_part_rack_contact(rack_log): evaluation label, first tick with a part-rack contact in a raise stage.
- raise_loss_monitor(rows): replay of the finger-error monitor over the raise. Default off; not wired into the bench.
- part_lost_record(evid): evaluation record of truth part-hand contact before the insert.
- in_hand_events(rack_log): evaluation record, SHIFTED (always) and LOST (150 mm rule) before release.
"""
import numpy as np

# ---- policy-available monitor (thresholds from the no-contact raises, see NOTES 39bj; not tuned on run A) ----
FE_BASE_MIN = 0.03      # the grip offset is established when max |finger error| is above this over the baseline window
FE_LOST = 0.02          # the grip is 'lost' when max |finger error| is below this
FE_HOLD_TICKS = 20      # ... for this many consecutive ticks (20 ms at 1 kHz)
BASE_TICKS = 300        # baseline window: the first 0.3 s of the raise stage


def first_part_rack_contact(rack_log, stage_prefix='raise'):
    """Evaluation label: (t, stage) of the first tick with a part-rack contact in a raise stage, else the first in any stage."""
    for r in rack_log or []:
        if r.get('part_rack') and str(r.get('stage', '')).startswith(stage_prefix):
            return float(r['t']), r['stage']
    for r in rack_log or []:
        if r.get('part_rack'):
            return float(r['t']), r['stage']
    return None, None


def _fe_max(r):
    fe = r.get('fing_err')
    if fe is None:
        return None
    return float(np.max(np.abs(np.asarray(fe, float))))


def raise_loss_monitor(rows, stage='raise trim'):
    """Replay over the raise rows. Returns dict(t_lost, idx, baseline, reason) or None when no loss is flagged.

    After BASE_TICKS of the stage with the baseline above FE_BASE_MIN, flags the first run of FE_HOLD_TICKS
    consecutive ticks with max |finger error| below FE_LOST. The reported t_lost is the tick at which the run completes.
    """
    seq = [(i, r) for i, r in enumerate(rows) if r.get('stage') == stage and _fe_max(r) is not None]
    if len(seq) <= BASE_TICKS:
        return None
    base = float(np.median([_fe_max(r) for _, r in seq[:BASE_TICKS]]))
    if base < FE_BASE_MIN:
        return dict(t_lost=None, idx=None, baseline=base, reason='no grip offset at baseline')
    run = 0
    for k in range(BASE_TICKS, len(seq)):
        i, r = seq[k]
        run = run + 1 if _fe_max(r) < FE_LOST else 0
        if run >= FE_HOLD_TICKS:
            return dict(t_lost=float(r['t']), idx=i, baseline=base,
                        reason='part lost or contact (finger error collapsed)')
    return None


class LiveLossMonitor:
    """DEVELOPMENT (NOTES 39bl, --standoff-raise, default off): the streaming form of raise_loss_monitor, wired into the bench
    tick loop. Policy-available input only: max |finger command error| (rad) per 1 kHz tick. The baseline is the median over
    the first BASE_TICKS ticks of the 'raise trim' stage (the same window as the replay); the rule after the baseline is the
    replay's rule (FE_HOLD_TICKS consecutive ticks below FE_LOST). Thresholds are the module constants, unchanged.

    update(stage, fe) returns True on the tick the loss is flagged (once). The monitor keeps running after the raise
    (walk and hold stages) with the same thresholds. `t_lost` is the tick time the run completes.
    """

    def __init__(self):
        self._base_vals = []
        self.baseline = None
        self.active = False
        self.inactive_reason = None
        self._run = 0
        self.t_lost = None
        self.n = 0

    def update(self, stage, fe, t=None):
        if fe is None:
            return False
        self.n += 1
        if self.baseline is None:
            if stage != 'raise trim':
                return False
            self._base_vals.append(float(fe))
            if len(self._base_vals) < BASE_TICKS:
                return False
            self.baseline = float(np.median(self._base_vals))
            if self.baseline < FE_BASE_MIN:
                self.inactive_reason = 'no grip offset at baseline'
                return False
            self.active = True
            self._base_vals = []
            return False
        if not self.active or self.t_lost is not None:
            return False
        self._run = self._run + 1 if float(fe) < FE_LOST else 0
        if self._run >= FE_HOLD_TICKS:
            self.t_lost = None if t is None else float(t)
            return True
        return False


# ---- evaluation: truth part-hand contact before the insert ----
LOSS_GAP_TICKS = 50     # a hand-contact run (or gap) of this many ticks counts as sustained


def _runs(flags):
    """Run-length encoding: list of (value, start_index, length)."""
    out = []
    for i, f in enumerate(flags):
        if out and out[-1][0] == f:
            out[-1][2] += 1
        else:
            out.append([f, i, 1])
    return out


# The window end for the 'part_lost' field (NOTES 39bk task 2): the first tick of a release stage. Set-down is not an
# end: the hand still holds the part there.
RELEASE_START_STAGES = ('release', 'limp', 'open out')
# Note: RELEASE_STAGES below (used by in_hand_events) also ends at set-down; RELEASE_START_STAGES does not, so a drop
# during set-down can show in in_hand.lost but not in part_lost.


def part_lost_record(evid, gap_ticks=LOSS_GAP_TICKS, end_stages=None):
    """Evaluation field (truth labels). evid: sequence of (t, stage, part_hand, part_rack) per tick.

    end_stages=None (the pre-insert record, field 'part_lost_pre_insert'): the window is every tick before the first
    'insert' tick (the whole run when there is no insert): raise, align, re-estimate hold, replan-refused hold, settle
    and free settle all count.
    end_stages=RELEASE_START_STAGES (field 'part_lost'): the window is every tick before the first tick of a release
    stage, so a part lost during insertion is inside the window.
    lost is True when, after the first part-hand contact, a gap of gap_ticks or more ticks occurs and no sustained
    contact (gap_ticks or more) follows it. A brief touch after a long gap does not clear the loss.
    lost is False when no such gap follows the contact; None when there is no evidence or no part-hand contact.
    """
    if not evid:
        return dict(lost=None, t_lost=None, first_rack_contact=None, basis='no evidence recorded')
    if end_stages is None:
        end = next((k for k, e in enumerate(evid) if e[1] == 'insert'), len(evid))
    else:
        end = next((k for k, e in enumerate(evid) if e[1] in end_stages), len(evid))
    win = list(evid[:end])
    if not win:
        return dict(lost=None, t_lost=None, first_rack_contact=None, basis='no window before the end stage in the run')
    first_rack = next((float(e[0]) for e in win if e[3]), None)
    hand = [int(bool(e[2])) for e in win]
    if not any(hand):
        return dict(lost=None, t_lost=None, first_rack_contact=first_rack, basis='no part-hand contact in the window')
    first_on = hand.index(1)
    runs = [r for r in _runs(hand) if r[1] >= first_on]
    last_sustained_on = max((r[1] + r[2] for r in runs if r[0] == 1 and r[2] >= gap_ticks), default=None)
    lost_start = None
    for v, s, n in runs:
        if v == 0 and n >= gap_ticks and (last_sustained_on is None or s >= last_sustained_on):
            lost_start = s
            break
    if lost_start is None:
        return dict(lost=False, t_lost=None, first_rack_contact=first_rack,
                    basis='no sustained gap after the last sustained hand contact')
    return dict(lost=True, t_lost=float(win[lost_start][0]), first_rack_contact=first_rack,
                basis=f'part-hand contact absent for {gap_ticks} or more ticks, with no sustained contact after')


# ---- evaluation: two events, SHIFTED (always) and LOST (150 mm rule) ----
LOST_DISP_MM = 150.0    # LOST: in-hand displacement from the hold reference passes this before release starts.
                        # Set after seeing the 9312 data (recorded shifts reach about 75 mm, drops exceed 280 mm).
RELEASE_STAGES = ('release', 'set-down', 'limp')


def _rot_from_wxyz(q):
    w, x, y, z = [float(v) for v in np.asarray(q, float) / np.linalg.norm(q)]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def in_hand_events(rack_log, lost_mm=LOST_DISP_MM):
    """Evaluation record from the per-tick truth rows (hand_pos_mm, hand_quat, part_pos_mm, part_quat, stage).

    Reference: the part pose in the hand frame at the first 'raise trim' tick.
    Per tick before release (first tick of RELEASE_STAGES after the reference; end of log if none):
    displacement = |part position in the hand frame - reference| (mm); rotation = angle of the part relative to
    the hand against the reference (deg). SHIFTED = maximum displacement and, separately, maximum rotation.
    LOST = the first tick where displacement exceeds lost_mm (time recorded).
    """
    rows = [r for r in rack_log or [] if 'hand_quat' in r and 'part_quat' in r]
    ref_i = next((i for i, r in enumerate(rows) if r.get('stage') == 'raise trim'), None)
    if ref_i is None:
        return dict(shifted_max_mm=None, shifted_max_deg=None, shifted_t=None, shifted_deg_t=None, lost=None,
                    lost_t=None, release_t=None, reference_t=None, first_rack_contact=None,
                    basis='no raise stage in the log')
    rel_i = next((i for i, r in enumerate(rows) if i > ref_i and r.get('stage') in RELEASE_STAGES), len(rows))
    Rh0 = _rot_from_wxyz(rows[ref_i]['hand_quat'])
    Rp0 = _rot_from_wxyz(rows[ref_i]['part_quat'])
    p0 = Rh0.T @ (np.asarray(rows[ref_i]['part_pos_mm'], float) - np.asarray(rows[ref_i]['hand_pos_mm'], float))
    best_mm = (-1.0, None); best_deg = (-1.0, None); lost_t = None
    first_rack = next((float(r['t']) for r in rows if r.get('part_rack') and r.get('stage') in
                       ('raise trim', 'align at mouth', 'insert')), None)
    for i in range(ref_i, rel_i):
        r = rows[i]
        Rh = _rot_from_wxyz(r['hand_quat'])
        p = Rh.T @ (np.asarray(r['part_pos_mm'], float) - np.asarray(r['hand_pos_mm'], float))
        dmm = float(np.linalg.norm(p - p0))
        Rrel = Rh.T @ _rot_from_wxyz(r['part_quat']); Rrel0 = Rh0.T @ Rp0
        ang = float(np.degrees(np.arccos(np.clip((np.trace(Rrel0.T @ Rrel) - 1) / 2, -1, 1))))
        if dmm > best_mm[0]:
            best_mm = (dmm, float(r['t']))
        if ang > best_deg[0]:
            best_deg = (ang, float(r['t']))
        if lost_t is None and dmm > lost_mm:
            lost_t = float(r['t'])
    return dict(shifted_max_mm=round(best_mm[0], 2), shifted_max_deg=round(best_deg[0], 2),
                shifted_t=best_mm[1], shifted_deg_t=best_deg[1], lost=lost_t is not None, lost_t=lost_t,
                release_t=(float(rows[rel_i]['t']) if rel_i < len(rows) else None),
                reference_t=float(rows[ref_i]['t']), first_rack_contact=first_rack,
                basis=f'in-hand displacement from the raise-start reference, before release; LOST at {lost_mm} mm')
