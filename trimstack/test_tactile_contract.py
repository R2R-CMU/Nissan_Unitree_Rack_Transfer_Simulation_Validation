"""Tactile channel leakage and shape tests. The controller may see only two scalars, one per distal pad."""
import dataclasses, unittest
import numpy as np
from .policy import Sample
from .sensor_contract import validate
from . import sensor_replay as sr

def base(**kw):
    args = dict(t=1.0, joints=np.zeros(43), rates=np.zeros(43), gyro=np.zeros(3), accel=np.zeros(3))
    args.update(kw)
    return Sample(**args)

class TactileContract(unittest.TestCase):
    def test_sample_fields_are_exact(self):
        names = [f.name for f in dataclasses.fields(Sample)]
        # wrist_depth and wrist_frame_s are the opt-in dock wrist channel (inhand_dock), None on every other run.
        self.assertEqual(names, ['t','joints','rates','gyro','accel','rgb','depth','frame_s','tactile','wrist_depth','wrist_frame_s'])

    def test_accepts_two_scalars(self):
        validate(base(tactile=np.array([0.3, 0.0])))

    def test_rejects_wrong_shape_or_range(self):
        for bad in (np.zeros(3), np.zeros((2,1)), np.array([-0.1, 0.]), np.array([501., 0.]),
                    np.array([np.nan, 0.]), np.zeros(2, dtype=np.float32)):
            with self.assertRaises(ValueError):
                validate(base(tactile=bad))

    def test_bus_schema_is_94_columns(self):
        with self.assertRaises(ValueError):
            sr.bus_check(np.zeros((2, 92)), .001)
        sr.bus_check(np.zeros((2, 94)), .001)

    def test_replay_sample_uses_last_two_columns_only(self):
        row = np.arange(94, dtype=float) + 0.5
        s = sr.sample(1.0, row, None, None, None)
        self.assertEqual(s.tactile.shape, (2,))
        np.testing.assert_array_equal(s.tactile, row[92:94])

if __name__ == '__main__':
    unittest.main()
