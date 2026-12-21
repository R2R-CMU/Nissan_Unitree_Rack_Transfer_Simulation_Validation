"""collision_message (motion.py): the rack or self collision text, with and without TRIM_CONTACT_DEPTH. Pure text; no sim."""
import unittest
from unittest import mock

from trimstack import motion


HITS = [(['left_hand_thumb_1_link', 'left_hip_roll_link'], -0.0037),
        (['left_hip_roll_link', 'left_hand_thumb_2_link'], -0.0072)]


class CollisionMessageTests(unittest.TestCase):
    def test_flag_off_keeps_the_first_contact_text(self):
        msg = motion.collision_message(HITS, depth=False)
        self.assertEqual(msg, 'rack or self collision: left_hand_thumb_1_link, left_hip_roll_link')

    def test_flag_off_matches_the_pre_change_format(self):
        # The text before this change was 'rack or self collision: ' + ', '.join(names) for the first contact.
        self.assertEqual(motion.collision_message(HITS[1:], depth=False),
                         'rack or self collision: left_hip_roll_link, left_hand_thumb_2_link')

    def test_flag_on_lists_every_contact_with_its_distance(self):
        msg = motion.collision_message(HITS, depth=True)
        self.assertTrue(msg.startswith('rack or self collision: left_hand_thumb_1_link, left_hip_roll_link | contacts: '))
        self.assertIn('left_hand_thumb_1_link <-> left_hip_roll_link dist -0.0037 m', msg)
        self.assertIn('left_hip_roll_link <-> left_hand_thumb_2_link dist -0.0072 m', msg)

    def test_default_uses_the_module_flag(self):
        with mock.patch.object(motion, 'CONTACT_DEPTH', True):
            self.assertIn('| contacts:', motion.collision_message(HITS))
        with mock.patch.object(motion, 'CONTACT_DEPTH', False):
            self.assertNotIn('contacts', motion.collision_message(HITS))

    def test_empty_hits_is_refused(self):
        with self.assertRaises(ValueError):
            motion.collision_message([])


if __name__ == '__main__':
    unittest.main()
