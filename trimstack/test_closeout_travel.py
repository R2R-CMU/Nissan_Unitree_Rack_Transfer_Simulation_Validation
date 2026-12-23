"""A step-in brakes only on measured travel: an accepted fit must show STEP_TRAVEL_M since its rest. Dead reckoning
between fits extends a measured drop; it cannot create one from the commanded speed alone."""
import unittest

from trimstack import closeout as C


def stepwalk(step_r0=0.50, last_valid=0.49):
    st = C.CloseoutState(aim=0.38)
    st.stage = 'stepwalk'
    st.step_ins = 1
    st.first_done = True
    st.step_r0 = step_r0
    st.step_speed = 0.28
    st.last_valid_range = last_valid
    st.last_fit_t = 0.8
    return st


class MeasuredTravel(unittest.TestCase):
    def test_dead_reckoned_brake_needs_a_measured_drop(self):
        st = stepwalk(step_r0=0.50, last_valid=0.49)          # no measured travel yet (0.01 < 0.02)
        act = C.decide(st, 1.0, None, None, None, 0.28, False, False)
        self.assertEqual(act, ('walk', 0.28))

    def test_dead_reckoned_brake_after_measured_drop(self):
        st = stepwalk(step_r0=0.50, last_valid=0.47)          # measured 0.03 m: dead reckoning may brake
        act = C.decide(st, 1.0, None, None, None, 0.28, False, False)
        self.assertEqual(act, ('brake', None))

    def test_fit_brake_needs_a_measured_drop(self):
        st = stepwalk(step_r0=0.50, last_valid=0.49)
        act = C.decide(st, 0.9, 0.46, 0.02, 0.0, 0.28, False, True, frame_id='a')
        self.assertEqual(act, ('brake', None))               # the fit itself shows 0.04 m of travel
        st2 = stepwalk(step_r0=0.50, last_valid=0.49)
        act2 = C.decide(st2, 0.9, 0.49, 0.02, 0.0, 0.28, False, True, frame_id='a')
        self.assertEqual(act2, ('walk', 0.28))               # 0.01 m: no brake


if __name__ == '__main__':
    unittest.main()


class BlindStep(unittest.TestCase):
    def test_step_with_no_fit_and_no_measured_drop_holds(self):
        st = stepwalk(step_r0=0.50, last_valid=0.49)
        act = C.decide(st, 1.35, None, None, None, 0.28, False, False)   # 0.55 s since the last fit (over STEP_BLIND_S, under NO_FIT_NEAR_S)
        self.assertEqual(act, ('hold', 'step_no_measurement'))
