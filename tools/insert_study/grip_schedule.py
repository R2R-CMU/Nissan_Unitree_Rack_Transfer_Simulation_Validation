"""Shared grip schedule for the insert study (used by close_study.py and hand_pinch_trial.py).

open_pose:  candidate open pose, optionally opened open_extra times the close-open travel beyond it (joint limits respected).
close_pose: per-joint closing fraction f in [0, 1]. 'sim' closes all joints together; 'opp_first' closes the
            non-thumb digits over the first half of the closing phase and the thumb over the second half.
opposing_digit / grip_passed: the post-close grip assertion (thumb and an opposing digit each >= threshold N).
"""
import numpy as np

THUMB_IDX = [0, 1, 2]          # right_hand_thumb_0..2 in NAMES order
GRIP_MIN_N = 3.0


def open_pose(op_raw, cl, open_extra=0.0, lo=None, hi=None):
    op_raw = np.asarray(op_raw, float)
    if not open_extra:
        return op_raw.copy()
    op = op_raw - open_extra * (np.asarray(cl, float) - op_raw)
    if lo is not None and hi is not None:
        op = np.clip(op, lo, hi)
    return op


def close_pose(f, order, op, cl):
    op = np.asarray(op, float); cl = np.asarray(cl, float)
    if order == 'sim':
        return op + f * (cl - op)
    if order == 'opp_first':
        q = np.zeros(7)
        for j in range(7):
            s, e = (0.5, 1.0) if j in THUMB_IDX else (0.0, 0.5)
            g = float(np.clip((f - s) / max(e - s, 1e-9), 0.0, 1.0))
            q[j] = op[j] + g * (cl[j] - op[j])
        return q
    raise ValueError('unknown close order: %s' % order)


def opposing_digit(digits):
    """The non-thumb digit of a candidate's contact digits (first one), as used by close_study."""
    return [k for k in digits if k != 'thumb'][0]


def grip_passed(normal_N, opp_digit, threshold=GRIP_MIN_N):
    return bool(normal_N['thumb'] >= threshold and normal_N[opp_digit] >= threshold)
