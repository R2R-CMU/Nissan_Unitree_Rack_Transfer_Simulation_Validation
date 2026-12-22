"""Unit checks for trimstack/hold_fusion.py (39bx). Synthetic inputs only; no truth, no records, no simulator run."""
import collections

import numpy as np

from trimstack import hold_fusion as hf


def _filter():
    """Filter with the default parameters, built without a leg model (the leg pose is passed in)."""
    f = hf.HoldFusion.__new__(hf.HoldFusion)
    f.d_max = 0.5 * 0.141
    f.R = np.diag([(2e-3) ** 2] * 3 + [np.radians(0.3) ** 2] * 3)
    f.delay = 0.12
    f.Q = np.array([2.5e-6] * 3 + [np.radians(0.01) ** 2] * 3 + [np.radians(0.002) ** 2])
    f.P = np.diag([(3e-3) ** 2] * 3 + [np.radians(0.3) ** 2] * 3 + [np.radians(0.1) ** 2])
    f.x = np.zeros(7)
    f.t0 = 0.0
    f.T_key = None
    f.T_leg0_inv = None
    f.t = None
    f.hist = collections.deque()
    f.pending = []
    f.consec_rej = 0
    f.invalid = False
    f.counts = dict(accepted=0, rej_pos=0, rej_rot=0, rej_maha=0, rej_bound=0, late_lookup=0)
    return f


def _leg(t):
    """Synthetic leg pose: 5 mm/s drift plus 2 mm sway at 0.6 Hz."""
    T = np.eye(4)
    T[:3, 3] = [0.005 * t + 0.002 * np.sin(2 * np.pi * 0.6 * t), 0., 0.]
    return T


def _feed(f, times, H, meas):
    """meas: dict exposure time -> measured hand pose. Returns the fused hand pose series."""
    outs = []
    for t in times:
        f.step(t, _leg(t), H)
        if t in meas:
            f.offer(t, meas[t], H)
        f.release(t)
        outs.append(f.pose(f.x, t, _leg(t)) @ H)
    return outs


def _clean_meas(times, H, extra=None):
    meas = {}
    for t in times[::10]:
        Tm = _leg(t) @ H
        if extra and t in extra:
            Tm = Tm.copy()
            Tm[:3, 3] += extra[t]
        meas[t] = Tm
    return meas


def test_key_and_consistent_measurements_accepted():
    H = np.eye(4)
    H[:3, 3] = [0.3, -0.2, 0.1]
    times = [round(0.01 * i, 4) for i in range(301)]
    f = _filter()
    f.set_key(0.0, np.eye(4), _leg(0.0))
    _feed(f, times, H, _clean_meas(times, H))
    assert f.counts['accepted'] > 20, f.counts
    assert f.counts['rej_pos'] + f.counts['rej_rot'] + f.counts['rej_maha'] == 0, f.counts


def test_spike_and_alias_rejected():
    H = np.eye(4)
    H[:3, 3] = [0.3, -0.2, 0.1]
    times = [round(0.01 * i, 4) for i in range(301)]
    extra = {1.0: np.array([0.044, 0., 0.]), 2.0: np.array([0., 0.141, 0.])}
    f = _filter()
    f.set_key(0.0, np.eye(4), _leg(0.0))
    _feed(f, times, H, _clean_meas(times, H, extra))
    assert f.counts['rej_pos'] >= 2, f.counts
    assert np.linalg.norm(f.x[:3]) < 3e-3, f.x


def test_causality_future_inputs_do_not_change_past():
    H = np.eye(4)
    H[:3, 3] = [0.3, -0.2, 0.1]
    times = [round(0.01 * i, 4) for i in range(301)]
    f1 = _filter()
    f1.set_key(0.0, np.eye(4), _leg(0.0))
    o1 = _feed(f1, times, H, _clean_meas(times, H, {2.0: np.array([0., 0.141, 0.])}))
    f2 = _filter()
    f2.set_key(0.0, np.eye(4), _leg(0.0))
    late = {t: np.eye(4) for t in []}
    o2 = _feed(f2, times, H, _clean_meas(times, H, {2.5: np.array([0.05, 0., 0.])}))
    for i, t in enumerate(times):
        if t < 2.0 - 0.13:          # before any measurement that differs can be released
            assert np.allclose(o1[i], o2[i], atol=1e-12), t


if __name__ == '__main__':
    test_key_and_consistent_measurements_accepted()
    test_spike_and_alias_rejected()
    test_causality_future_inputs_do_not_change_past()
    print('ok')
