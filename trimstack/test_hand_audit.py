"""Run python -m unittest trimstack.test_hand_audit with TRIM_ROOT set to the release."""
import unittest

import mujoco as mj
import numpy as np

from .hand_audit import HandAudit
from .job import ROOT


class HandAuditTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.full = mj.MjModel.from_xml_path(str(ROOT / 'g1_free.xml'))
        cls.single = mj.MjModel.from_xml_path(str(ROOT / 'fine_S01.xml'))

    @staticmethod
    def pairs(model, *pairs):
        def geom(name):
            ids = np.flatnonzero((model.geom_bodyid == model.body(name).id) &
                                 ((model.geom_contype | model.geom_conaffinity) != 0))
            return ids[0]
        return np.array([[geom(a), geom(b)] for a, b in pairs], dtype=np.int32)

    def test_opposition_needs_two_right_digits(self):
        thumb = 'right_hand_thumb_2_link'
        index = 'right_hand_index_1_link'
        self.assertTrue(HandAudit.opposed({thumb, index}))
        self.assertTrue(HandAudit.opposed({thumb, 'right_hand_middle_0_link'}))
        for other in ({thumb, 'left_hand_index_1_link'}, {index, 'left_hand_thumb_2_link'},
                      {thumb, 'right_wrist_yaw_link'}, {thumb, 'right_hand_index_fake_link'},
                      {'left_hand_thumb_2_link', 'left_hand_middle_1_link'}, set()):
            self.assertFalse(HandAudit.opposed(other))

    def test_early_contact_latches_across_steps(self):
        hands = HandAudit(self.full)
        hands.observe(self.pairs(self.full, ('left_shoulder_pitch_link', 'source_cart'),
                                 ('part_S30', 'left_hand_index_0_link')), 0)
        hands.observe(self.pairs(self.full, ('target_cart', 'left_elbow_link'),
                                 ('left_wrist_pitch_link', 'part_S01')), 5)
        hands.observe(np.empty((0, 2), dtype=np.int32), 6)
        self.assertFalse(hands.clean)
        self.assertEqual(hands.report(), dict(
            right_only_clean=False, left_contact_steps=2, first_left_contact_step=0,
            left_contact_links=['left_elbow_link', 'left_hand_index_0_link',
                                'left_shoulder_pitch_link', 'left_wrist_pitch_link'],
            left_contact_targets=['part_S01', 'part_S30', 'source_cart', 'target_cart']))

    def test_unrelated_contacts_do_not_count(self):
        hands = HandAudit(self.full)
        hands.observe(self.pairs(self.full, ('part_S01', 'source_cart'),
                                 ('right_hand_thumb_1_link', 'part_S01'),
                                 ('left_elbow_link', 'left_hand_index_0_link'),
                                 ('left_ankle_roll_link', 'target_cart')), 7)
        self.assertTrue(hands.clean)
        self.assertIsNone(hands.report()['first_left_contact_step'])

    def test_single_part(self):
        hands = HandAudit(self.single)
        hands.observe(self.pairs(self.single, ('part', 'left_hand_thumb_2_link')), 22)
        self.assertFalse(hands.clean)
        self.assertEqual(hands.report()['left_contact_targets'], ['part'])


if __name__ == '__main__':
    unittest.main()
