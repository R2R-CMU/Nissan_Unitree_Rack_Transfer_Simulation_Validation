"""Effort-maintaining right-hand grip for the carry (TRIM_CARRY_GRIP_EFFORT, development only, default off).

Each carry tick, every right-hand finger joint with a closing effort at the end of the pick hold gets a position
target of sensed + tau_des/kp, so the PD law commands tau_des (minus damping) while the part shifts in the hand.
tau_des is the joint's commanded effort at the hold: the hold law evaluated on encoders and rates at the carry start.
Inputs are proprioceptive only (joints, rates, the stored hold law). No tactile, contact or truth input.

Modes (TRIM_CARRY_GRIP_MODE): literal (target = sensed + tau_des/kp) or floor (the more closed of that target and the
fixed hold target, along the closing direction, so the effort is never below tau_des and stiffness is kept).
Bounds: target inside the joint range, between the hold target and hold + s*cap/kp (cap = per-joint max overdrive
effort, default the actuator force limit), target changes at most rate rad per tick.
"""
import numpy as np

MODES = ('literal', 'floor')
MIN_NM = 0.02   # joints whose hold effort is below this keep the fixed hold target (no closing effort to maintain)


def hold_effort(ff, kp, target, sensed, qd, kd, limit):
    """Commanded effort of the pick hold law at one instant (arrays over the hand joints), clipped to the force limit."""
    return np.clip(ff + kp*(target - sensed) - kd*qd, -limit, limit)


def grip_target(tau, kp, sensed, hold_tgt, prev, lo, hi, cap, rate, mode='literal'):
    """Next finger targets and the per-joint overdrive-cap flags.

    All arguments are arrays over the hand joints (same order). prev is the previous target; the returned target
    moves from prev by at most rate. Returns (tgt, cap_hit): cap_hit is True where the offset reached cap/kp.
    """
    if mode not in MODES:
        raise ValueError('TRIM_CARRY_GRIP_MODE must be one of ' + ', '.join(MODES))
    tau = np.asarray(tau, float)
    active = np.abs(tau) >= MIN_NM
    sign = np.where(tau >= 0., 1., -1.)
    eff = sensed + tau/kp
    if mode == 'floor':
        eff = np.where(active, sign*np.maximum(sign*eff, sign*hold_tgt), eff)
    # Max overdrive is measured from the hold target along the closing direction (not from the moving sensed value,
    # which would let a free finger run to its joint limit): the effort target stays between hold and hold + s*cap/kp.
    far = hold_tgt + sign*(cap/kp)
    cap_hit = active & (sign*(eff - far) > 0.)
    # literal: only the far side is bounded (the target may sit short of the hold target); floor already took the
    # more closed of eff and the hold target above, so it is bounded on the far side only as well.
    raw = np.where(tau >= 0., np.minimum(eff, far), np.maximum(eff, far))
    raw = np.clip(raw, lo, hi)
    raw = np.where(active, raw, hold_tgt)
    tgt = prev + np.clip(raw - prev, -rate, rate)
    return np.clip(tgt, lo, hi), cap_hit


def initial_target(tau, kp, sensed, hold_tgt, lo, hi, cap, mode='literal'):
    """Target at the hold instant, used as the rate-limit reference so the first carry tick is continuous."""
    return grip_target(tau, kp, sensed, hold_tgt, np.asarray(hold_tgt, float), lo, hi, cap, np.inf, mode)[0]
