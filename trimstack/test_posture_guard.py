"""Posture guard (carry.posture_guard_action, TRIM_ONE_CLOSEOUT): a failed carry posture plan gets one retry, then the
run holds with the reason; the walk never starts silently after a failed plan."""
import unittest

from trimstack import carry


class PostureGuard(unittest.TestCase):
    def test_first_failure_retries(self):
        self.assertEqual(carry.posture_guard_action('failed', 0), 'retry')

    def test_second_failure_holds(self):
        self.assertEqual(carry.posture_guard_action('failed', 1), 'hold')

    def test_pending_plan_holds_the_pick_law(self):
        self.assertEqual(carry.posture_guard_action(None, 0), 'pending')
        self.assertEqual(carry.posture_guard_action(None, 1), 'pending')

    def test_planned_status_is_not_a_failure(self):
        self.assertEqual(carry.posture_guard_action('planned', 0), 'pending')

    def test_flow_one_retry_then_hold(self):
        # the planning tick: a failed plan sets status failed; the guard resets it once to plan again
        status, tries, actions = 'failed', 0, []
        for _ in range(4):
            a = carry.posture_guard_action(status, tries)
            actions.append(a)
            if a == 'retry':
                tries += 1
                status = None                    # the next tick plans once more
            elif a == 'hold':
                break
            else:
                status = 'failed'                # the new plan fails again
        self.assertEqual(actions, ['retry', 'pending', 'hold'])
        self.assertEqual(tries, 1)


if __name__ == '__main__':
    unittest.main()
