"""TRIM_LEFT_REF_HOLD (default off): SONIC's left shoulder roll reference is the held roll when the flag is on."""
import os
import unittest
from types import SimpleNamespace

import numpy as np

from trimstack import left_rest as LR


class _Model:
    def __init__(self):
        self.ids = {'left_shoulder_roll_joint': 17}

    def actuator(self, name):
        return SimpleNamespace(id=self.ids[name])


class RefHold(unittest.TestCase):
    def setUp(self):
        self._old = os.environ.pop(LR.REF_ENV, None)

    def tearDown(self):
        os.environ.pop(LR.REF_ENV, None)
        if self._old is not None:
            os.environ[LR.REF_ENV] = self._old

    def test_default_off_leaves_reference(self):
        job = SimpleNamespace(targetq=np.full(43, 0.2))
        LR.write_ref_roll(job, _Model(), 0.40)
        self.assertEqual(job.targetq[17], 0.2)
        self.assertFalse(LR.ref_hold_on())

    def test_on_writes_held_roll_only_to_roll_actuator(self):
        os.environ[LR.REF_ENV] = '1'
        job = SimpleNamespace(targetq=np.full(43, 0.2))
        LR.write_ref_roll(job, _Model(), 0.40)
        self.assertAlmostEqual(job.targetq[17], 0.40)
        self.assertTrue(np.all(np.delete(job.targetq, 17) == 0.2))

    def test_none_roll_is_no_op_even_when_on(self):
        os.environ[LR.REF_ENV] = '1'
        job = SimpleNamespace(targetq=np.full(43, 0.2))
        LR.write_ref_roll(job, _Model(), None)
        self.assertEqual(job.targetq[17], 0.2)




class WalkWiring(unittest.TestCase):
    """Stubbed checks of the wiring: LocoSkill.hold_arms (no later overwrite) and TransferMission._held_roll (carry pick arm)."""

    def setUp(self):
        self._old = os.environ.pop(LR.REF_ENV, None)

    def tearDown(self):
        os.environ.pop(LR.REF_ENV, None)
        if self._old is not None:
            os.environ[LR.REF_ENV] = self._old

    def _skill(self, roll):
        from trimstack.locomotion import LocoSkill
        skill = SimpleNamespace(job=SimpleNamespace(targetq=np.full(43, 0.2)), arm_idx=np.array([17, 20]),
                                last_joints=np.full(43, 0.33), m=_Model(), left_roll=roll)
        return skill, LocoSkill

    def test_hold_arms_keeps_roll_reference_when_on(self):
        os.environ[LR.REF_ENV] = '1'
        skill, cls = self._skill(0.40)
        cls.hold_arms(skill)
        self.assertAlmostEqual(skill.job.targetq[17], 0.40)     # not the encoder value 0.33
        self.assertAlmostEqual(skill.job.targetq[20], 0.33)     # other arm joints keep the encoder value

    def test_hold_arms_unchanged_when_off(self):
        skill, cls = self._skill(0.40)
        cls.hold_arms(skill)
        self.assertAlmostEqual(skill.job.targetq[17], 0.33)

    def test_held_roll_reads_carry_pick_arm(self):
        from types import SimpleNamespace as NS
        from trimstack.carry import TransferMission
        fake = NS(carry=NS(pick=NS(arm=NS(left_roll=0.40))))
        self.assertEqual(TransferMission._held_roll(fake), 0.40)
        self.assertIsNone(TransferMission._held_roll(NS(carry=None)))


if __name__ == '__main__':
    unittest.main()
