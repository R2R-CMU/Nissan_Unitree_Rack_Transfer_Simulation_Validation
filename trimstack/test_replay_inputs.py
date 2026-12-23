"""Tests for the policy-side replay of the insertion continuation (trimstack/replay_inputs.py).

Runs without any recording. Needs the workcell model folder (TRIM_ROOT) and the constant path template
(TRIM_INSERT_CONSTANT_TEMPLATE); without them the tests are skipped with the reason shown.
TRIM_REPLAY_INPUTS=<insert_inputs.npz> enables the recording tests (modes A, R, N identical; P flagged).

NOT covered here (see replay_inputs.py): the carry tick that builds the inputs, the state estimator, the simulator.
"""
import os
import unittest

import numpy as np

from . import replay_inputs as RI

ROOT = os.environ.get('TRIM_ROOT')
TEMPLATE = os.environ.get('TRIM_INSERT_CONSTANT_TEMPLATE')
MODEL_OK = bool(ROOT and TEMPLATE and os.path.exists(TEMPLATE))


class SyntheticTruthIsNotRead(unittest.TestCase):
    """In own mode the continuation's only state reader (_state) must not touch the simulator truth channel.
    The planted fault (TRIM_TEST_PLANT_TRUTH_READ=1) makes the own-state callback read the truth channel; this test then fails."""

    def setUp(self):
        import os as _os
        self._env = dict(_os.environ)

    def tearDown(self):
        import os as _os
        _os.environ.clear(); _os.environ.update(self._env)

    @unittest.skipUnless(MODEL_OK, 'needs TRIM_ROOT and TRIM_INSERT_CONSTANT_TEMPLATE (workcell model and path template)')
    def test_own_state_does_not_read_the_truth_channel(self):
        reads = {'n': 0}

        def truth(t):
            reads['n'] += 1
            return np.eye(4), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])

        def own_state(t, joints, imu_quat):
            if os.environ.get('TRIM_TEST_PLANT_TRUTH_READ') == '1':
                truth(t)                                      # PLANTED: the policy reads the harness channel
            return np.eye(4), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])

        consts = dict(ki_att=0.5, hold_s=6.0, arm_t=2.0, blend_s=0.05)     # the run constants (as recorded in the v2 run)
        sha = RI._sha256(TEMPLATE)
        cont, m, leg_ids = RI.build_continuation(ROOT, TEMPLATE, own_state, truth, consts, sha)
        joints = np.zeros(43); imu = np.array([1.0, 0.0, 0.0, 0.0])
        for k in range(20):
            cont._state(0.001 * k, joints, imu)
        self.assertEqual(reads['n'], 0, 'own state read the truth channel %d times' % reads['n'])


@unittest.skipUnless(MODEL_OK and os.environ.get('TRIM_REPLAY_INPUTS'),
                     'needs TRIM_ROOT, TRIM_INSERT_CONSTANT_TEMPLATE and TRIM_REPLAY_INPUTS (the recorded insert_inputs.npz)')
class RecordingReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = os.environ['TRIM_REPLAY_INPUTS']

    def test_truth_random_or_nan_gives_identical_output(self):
        for mode in ('A', 'R', 'N'):
            res = RI.replay(self.path, mode, ROOT, TEMPLATE)
            self.assertTrue(res['identical_within_tol'], 'mode %s: %s' % (mode, res))

    def test_planted_perturbation_is_flagged(self):
        # mode P perturbs the own pelvis with a replay-generator value (no truth channel is read in P); it must be flagged
        res = RI.replay(self.path, 'P', ROOT, TEMPLATE)
        flagged = any(res.get(n + '_first_bad') and res[n + '_first_bad'].get('kind') == 'value' for n in ('out_legs', 'out_arm'))
        self.assertTrue(flagged and res['h_ready_mismatch_rows'] == 0, 'the planted perturbation was not flagged: %s' % res)


if __name__ == '__main__':
    unittest.main()
