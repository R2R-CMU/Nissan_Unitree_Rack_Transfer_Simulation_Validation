"""Feet-flat gate (S0-16 item 1): encoders and IMU only. Reference samples of the OUT2 walk and planted tilts (no simulator truth)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import numpy as np  # noqa: E402
import mujoco  # noqa: E402
from trimstack.foot_flat import FootFlat  # noqa: E402


def _model():
    root = os.environ.get('TRIM_ROOT', '')
    return mujoco.MjModel.from_xml_path(os.path.join(root, 'approach.xml'))


def _traj():
    p = os.environ.get('TRIM_OUT2_TRAJ', '')
    if not p:
        return None
    z = np.load(p, allow_pickle=True)
    return z['time'], z['qpos']


def test_reference_standing_feet_are_flat():
    tq = _traj()
    if tq is None:
        print('SKIP test_reference_standing_feet_are_flat: TRIM_OUT2_TRAJ unset'); return
    t, qp = tq
    g = FootFlat(_model())
    for T in (20.0, 27.0, 27.8):
        k = int(np.argmin(np.abs(t - T)))
        ok, met = g.flat(qp[k, 7:50], qp[k, 3:7])
        assert ok, (T, met)
    print('PASS test_reference_standing_feet_are_flat (20, 27.0, 27.8 s flat)')


def test_planted_ankle_tilt_is_not_flat():
    tq = _traj()
    if tq is None:
        print('SKIP test_planted_ankle_tilt_is_not_flat: TRIM_OUT2_TRAJ unset'); return
    t, qp = tq
    g = FootFlat(_model())
    k = int(np.argmin(np.abs(t - 27.8)))
    j = qp[k, 7:50].copy()
    m = g.m
    adr = m.jnt_qposadr[m.joint('left_ankle_roll_joint').id]
    j[adr - 7] += 0.03                      # about 1.7 deg of left ankle roll
    ok, met = g.flat(j, qp[k, 3:7])
    assert not ok and met['tilt_left_deg'] > 0.5, met
    print('PASS test_planted_ankle_tilt_is_not_flat (left tilt %.2f deg)' % met['tilt_left_deg'])


if __name__ == '__main__':
    test_reference_standing_feet_are_flat()
    test_planted_ankle_tilt_is_not_flat()
