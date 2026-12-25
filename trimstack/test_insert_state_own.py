"""S0-16a4 (TRIM_INSERT_STATE=own): the policy-side state never reads the harness truth channel.
Run: TRIM_ROOT=<workcell root> python -B -I trimstack/test_insert_state_own.py"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from trimstack import insert_cont as IC  # noqa: E402
from trimstack import carry as CR  # noqa: E402
from trimstack.foot_flat import FootFlat  # noqa: E402


def test_own_pelvis_planted_feet_and_policy_attitude(m):
    import mujoco as mj
    ff = FootFlat(m)
    joints = np.asarray(m.qpos0[7:50], float)
    q = Rot.from_euler('xy', [0.3, -0.2], degrees=True).as_quat()[[3, 0, 1, 2]]   # a small tilt, wxyz
    p, qq = IC.own_pelvis(ff, joints, q)
    assert np.allclose(qq, q / np.linalg.norm(q)), 'attitude must be the policy IMU attitude'
    d = ff.d
    d.qpos[:] = 0.0; d.qpos[0:3] = p; d.qpos[3:7] = qq; d.qpos[7:50] = joints
    mj.mj_kinematics(m, d)
    mid = 0.5 * (d.xpos[m.body('left_ankle_roll_link').id] + d.xpos[m.body('right_ankle_roll_link').id])
    assert abs(mid[0]) < 1e-9 and abs(mid[1]) < 1e-9, 'ankle midpoint is the origin at the gate (planted feet)'
    zlow = min(float(ff._foot_points(b)[:, 2].min()) for b in ff.bids)
    assert abs(zlow) < 1e-9, 'lowest sole point on the floor (z = 0)'
    print('  pelvis (m)', np.round(p, 4))


def test_state_own_never_calls_truth():
    calls = []

    def boom(_t):
        calls.append(_t)
        raise AssertionError('truth channel read in own mode')

    def own(t, joints, q):
        return ('W-own', 'p-own', 'q-own')
    c = object.__new__(IC.Continuation)
    c.insert = dict(state_mode='own', state=own, state_src=lambda: 'own test', truth=boom)
    out = c._state(1.0, None, None)
    assert out == ('W-own', 'p-own', 'q-own') and calls == [], 'own mode must not touch the truth channel'
    assert c.state_src == 'own test'
    c.insert = dict(state_mode='truth', state=None, truth=lambda _t: ('W-t', 'p-t', 'q-t'))
    assert c._state(1.0, None, None) == ('W-t', 'p-t', 'q-t') and c.state_src.startswith('engine truth')


def test_feed_truth_refused_in_own_mode():
    os.environ['TRIM_INSERT_STATE'] = 'own'
    try:
        try:
            CR.Carry.feed_truth(object(), ('W', 'p', 'q', 0.0))
        except ValueError as e:
            assert 'own' in str(e)
        else:
            raise AssertionError('feed_truth accepted a message in own mode')
    finally:
        os.environ.pop('TRIM_INSERT_STATE', None)


def test_label_in_the_log_agrees_with_the_mode():
    """insert_log.json said "truth fed" for every run, also for m1, which never got the truth. Judged on the written file, by the real end of the run (_finish)."""
    import json, tempfile
    want = {'own': 'own state, diagnostic; not a placed part', 'truth': 'truth fed, diagnostic', None: 'truth fed, diagnostic'}      # None: the older callers without a mode read the harness channel
    with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR')) as folder:
        for mode, label in want.items():
            c = object.__new__(IC.Continuation); c.log_file, c.log = os.path.join(folder, '%s.json' % mode), lambda *a: None
            c.insert = dict(cap_s=60., seated_hold_s=3., arm_delay_s=2., **({} if mode is None else dict(state_mode=mode)))
            c.bal = object.__new__(IC._HoldTorque); c.h_built_at = c.h_retake_t = c.h_retake_wall = None; c.h_timing_mark = ''
            c.path_file = c.first_step = c.move_state = c.ins_pool = None; c.move_reason, c.rows, c.move_log = '', [], []
            c._finish('test')
            got = json.load(open(c.log_file))['insert']
            assert got['label'] == label and got['state_mode'] == mode, (mode, got['label'], got['state_mode'])
            assert ('truth' in got['label']) == (got['state_mode'] != 'own') and ('own' in got['label']) == (got['state_mode'] == 'own')
    src = open(IC.__file__).read()
    assert src.count('label=INSERT_LABEL') == 1 and src.count('label=') == 1, 'the log has one label, taken from the table'


def test_only_one_reader_of_the_truth_channel():
    src = open(IC.__file__).read().splitlines()
    readers = [i for i, l in enumerate(src) if "['truth']" in l or "get('truth')" in l]
    assert len(readers) == 1, readers
    defs = [i for i in range(readers[0]) if src[i].lstrip().startswith('def ')]
    assert defs and src[defs[-1]].lstrip().startswith('def _state'), 'the reader must sit inside _state'


if __name__ == '__main__':
    root = os.environ.get('TRIM_ROOT')
    test_state_own_never_calls_truth(); print('PASS test_state_own_never_calls_truth')
    test_feed_truth_refused_in_own_mode(); print('PASS test_feed_truth_refused_in_own_mode')
    test_label_in_the_log_agrees_with_the_mode(); print('PASS test_label_in_the_log_agrees_with_the_mode')
    test_only_one_reader_of_the_truth_channel(); print('PASS test_only_one_reader_of_the_truth_channel')
    if not root:
        print('SKIP test_own_pelvis_planted_feet_and_policy_attitude (TRIM_ROOT unset)')
    else:
        import mujoco as mj
        m = mj.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml'))
        test_own_pelvis_planted_feet_and_policy_attitude(m); print('PASS test_own_pelvis_planted_feet_and_policy_attitude')
    print('rc=0')
