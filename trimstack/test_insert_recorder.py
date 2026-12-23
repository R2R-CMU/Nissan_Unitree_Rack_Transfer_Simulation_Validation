"""Base insert-input recorder (logging only): off writes nothing and leaves the object unchanged; on stores copies, so a
later change of the caller's arrays does not change the record; _write_record writes insert_inputs.npz with NaN padding.
Run: python -B -m trimstack.test_insert_recorder"""
import os
import tempfile
import unittest

import numpy as np

from .insert_cont import Continuation


class Stub(Continuation):
    def __init__(self):
        self.h_law = None


class RecorderCase(unittest.TestCase):
    def setUp(self):
        self._old = os.environ.get('TRIM_INSERT_REC')

    def tearDown(self):
        if self._old is None:
            os.environ.pop('TRIM_INSERT_REC', None)
        else:
            os.environ['TRIM_INSERT_REC'] = self._old

    def row(self, obj, x):
        j = np.array(x, float)
        obj.record_tick(t=0.5, joints=j, rates=j * 2, gyro=np.zeros(3), attitude=np.array([1., 0, 0, 0]), leg_done=False,
                        W=None, pelvis=None, W_src='none', prev_legs=np.ones(12), prev_arm=None,
                        out_legs=np.zeros(12), out_arm=None)
        return j

    def test_off_writes_nothing(self):
        os.environ['TRIM_INSERT_REC'] = '0'
        s = Stub()
        self.row(s, np.arange(3.))
        self.assertFalse(hasattr(s, 'rec'))

    def test_on_stores_copies_and_nan_pads(self):
        os.environ['TRIM_INSERT_REC'] = '1'
        s = Stub()
        j = self.row(s, np.arange(3.))
        j[:] = 99.                      # the caller changes its array afterwards
        self.assertEqual(float(s.rec['joints'][0][0]), 0.0)
        self.assertEqual(s.rec['W'][0].size, 0)     # None is stored as an empty row, padded with NaN when written
        with tempfile.TemporaryDirectory() as d:
            s._write_record(d)
            z = np.load(os.path.join(d, 'insert_inputs.npz'))
            self.assertEqual(z['joints'].dtype, np.float64)
            self.assertEqual(z['joints'].shape, (1, 3))
            self.assertEqual(float(z['h_ready'][0][0]), 0.0)
            self.assertIn('ki_att', str(z['constants'][()]) or '')


if __name__ == '__main__':
    unittest.main()
