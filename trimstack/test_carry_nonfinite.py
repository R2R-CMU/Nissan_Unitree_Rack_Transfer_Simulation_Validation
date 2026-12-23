"""Non-finite sensor guard in carry.Carry._finite_guard (coordinator 2026-12-23).

Finite input must pass through as the same object (normal path unchanged); a non-finite joints, rates or gyro reuses the
last finite value for at most NONFINITE_TICKS ticks, then the run stops with a reason. Run: python -B -I trimstack/test_carry_nonfinite.py
"""
import os, sys, types
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from trimstack import carry as C  # noqa: E402


def _obs(t, joints=None, rates=None, gyro=None):
    return types.SimpleNamespace(t=t, joints=np.linspace(0, 1, 43) if joints is None else joints,
                                 rates=np.zeros(43) if rates is None else rates,
                                 gyro=np.array([0.01, 0.0, -0.02]) if gyro is None else gyro)


def _stub():
    return types.SimpleNamespace()   # _finite_guard uses only the instance attributes it creates


def test_finite_input_passes_through_unchanged():
    s = _stub()
    o = _obs(1.0)
    out, stop = C.Carry._finite_guard(s, o)
    assert out is o and stop is None
    assert s._nf_count == 0


def test_nan_gyro_reuses_last_finite_value_and_counts():
    s = _stub()
    good = _obs(1.0)
    C.Carry._finite_guard(s, good)
    bad = _obs(1.001, gyro=np.array([np.nan, 0.0, 0.0]))
    out, stop = C.Carry._finite_guard(s, bad)
    assert stop is None and np.all(np.isfinite(out.gyro))
    assert np.allclose(out.gyro, good.gyro)
    assert bad.gyro[0] != bad.gyro[0]          # the input object itself is not altered


def test_nan_joints_substituted_for_twenty_ticks_then_stop_with_reason():
    s = _stub()
    good = _obs(1.0)
    C.Carry._finite_guard(s, good)
    for k in range(C.NONFINITE_TICKS):
        out, stop = C.Carry._finite_guard(s, _obs(1.001 + 0.001 * k, joints=np.full(43, np.nan)))
        assert stop is None, (k, stop)
        assert np.allclose(out.joints, good.joints)
    out, stop = C.Carry._finite_guard(s, _obs(1.1, joints=np.full(43, np.nan)))
    assert out is None and stop is not None and 'non-finite' in stop and 'joints' in stop, stop


def test_recovery_resets_the_count():
    s = _stub()
    C.Carry._finite_guard(s, _obs(1.0))
    for k in range(C.NONFINITE_TICKS):
        C.Carry._finite_guard(s, _obs(1.1 + k, rates=np.full(43, np.nan)))
    out, stop = C.Carry._finite_guard(s, _obs(2.0))
    assert stop is None and s._nf_count == 0
    out, stop = C.Carry._finite_guard(s, _obs(2.001, gyro=np.array([np.inf, 0, 0])))
    assert stop is None                        # a new burst starts a new count


def test_nan_from_the_first_tick_stops_with_reason():
    s = _stub()
    out, stop = C.Carry._finite_guard(s, _obs(0.0, gyro=np.array([np.nan, 0, 0])))
    assert out is None and 'no finite value before' in stop


def test_run1_recorded_joints_are_finite_and_pass_through():
    traj = os.environ.get('TRIM_RUN1_TRAJ')
    if not traj or not os.path.exists(traj):
        print('SKIP test_run1_recorded_joints_are_finite_and_pass_through (TRIM_RUN1_TRAJ unset)')
        return
    z = np.load(traj, allow_pickle=True)
    qp = z['qpos']
    assert np.all(np.isfinite(qp))
    s = _stub()
    for k in range(qp.shape[0]):
        o = _obs(float(z['time'][k]), joints=qp[k, 7:50])
        out, stop = C.Carry._finite_guard(s, o)
        assert out is o and stop is None


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
