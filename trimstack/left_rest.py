"""DEVELOPMENT, default OFF: left-arm rest posture with a wider left shoulder roll.

Why: in the self-clearance audit (validation/insert_tail_study/SELF_CLEARANCE_NOTES.md) the left thumb overlaps the
left hip pitch link at the start-state roll (0.12 rad). Replaying the recorded samples with only the roll replaced,
the smallest left-arm distance to legs/pelvis over all recorded phases is: 0.30 -8.3 mm (overlap), 0.35 +11.3 mm,
0.40 +30.7 mm, 0.45 +44.4 mm, 0.50 > 50 mm; 0.12 baseline -48.1 mm. Source cart > 50 mm at every value.
Nothing here is switched on: the helper is called only when a caller asks for it.

Scope of the hook: the left-arm term of the bench composer is zero until the first tick of the bench 'stand' stage and
then ramps in over --left-ramp-s, so an offset through --left-offset-joints changes the roll from the stand stage onward
only. carry.py commands its own left-arm hold (left_hold) and is NOT covered: the turn/orient and carry-walk overlaps
need a separate hook there.

Offset limit: the composer (insert_bench.py, --left-offset-joints) refuses |offset| > 0.3 rad, so from the 0.12 start
roll only targets up to 0.42 can be reached through it. Targets 0.45 and 0.50 are refused by roll_offset().
"""
import math

import numpy as np

# index of the left shoulder roll in the 43-joint command vector (waist 12..14, left arm 15..21, right arm 29..35)
LEFT_ROLL_K = 16
LEFT_ROLL_JOINT = 'left_shoulder_roll_joint'
ROLL_MIN_RAD = 0.30      # lower end of the requested range; 0.30 itself OVERLAPS (-8.3 mm), so the default is 0.35
ROLL_MAX_RAD = 0.50      # upper end of the requested range (clear, > 50 mm)
DEFAULT_ROLL_RAD = 0.35  # smallest tested value with >= 10 mm to legs and pelvis in every recorded phase
OFFSET_MAX_RAD = 0.30    # composer limit for --left-offset-joints (insert_bench.py)


def _finite(x, what):
    v = float(x)
    if not math.isfinite(v):
        raise ValueError('%s must be finite, got %r' % (what, x))
    return v


def checked_roll(value):
    """Validate a requested roll (rad). Raises ValueError outside [ROLL_MIN_RAD, ROLL_MAX_RAD] or if not finite."""
    v = _finite(value, 'left shoulder roll')
    if not (ROLL_MIN_RAD <= v <= ROLL_MAX_RAD):
        raise ValueError('left shoulder roll must be in [%.2f, %.2f] rad, got %r' % (ROLL_MIN_RAD, ROLL_MAX_RAD, value))
    return v


def roll_offset(start_roll, target_roll):
    """Offset for --left-offset-joints so that the roll goes from start_roll to target_roll.

    Raises ValueError if the target is out of range or the offset exceeds the composer limit OFFSET_MAX_RAD."""
    start = _finite(start_roll, 'start roll')
    off = checked_roll(target_roll) - start
    if abs(off) > OFFSET_MAX_RAD + 1e-12:
        raise ValueError('offset %.3f rad from start %.3f to target %.3f exceeds the composer limit %.2f rad'
                         % (off, start, float(target_roll), OFFSET_MAX_RAD))
    return off


def apply_left_rest(vec43, enabled=False, target_roll=DEFAULT_ROLL_RAD):
    """Return the 43-joint vector with the left shoulder roll set to target_roll when enabled.

    Off (default): returns the input object unchanged. On: returns a new float ndarray in which only index LEFT_ROLL_K differs."""
    if not enabled:
        return vec43
    out = np.array(vec43, dtype=float)
    if out.shape != (43,):
        raise ValueError('expected a 43-joint command vector, got shape %s' % (out.shape,))
    out[LEFT_ROLL_K] = checked_roll(target_roll)
    return out
