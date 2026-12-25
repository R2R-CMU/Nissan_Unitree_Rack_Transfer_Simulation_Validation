import unittest

from . import run_b_connection as RC
from . import run_b_flow as RB


def plan_stub(state, W0):
    """STUB planner (labelled): fixed outputs, no planning."""
    return {'path': 'nominal-stub', 'planning_ticks': 300, 'pelvis_pos': [0.0, 0.0, 0.8], 'pelvis_quat': [1.0, 0.0, 0.0, 0.0]}


def corr_wide(paths, shift, W, t, leg=1, q_now=None, t_start=None, **kw):
    return {'path': ('c', leg), 'planning_ticks': 300, 't_to_x0_s': 2.5 if leg == 1 else None,
            't_to_stop_s': 2.5 if leg == 1 else 4.0, 't_to_stop_end_s': 5.0 if leg == 1 else 4.0,
            'margins_mm': {'part_y+': 20.0, 'part_y-': 20.0, 'part_z-': 20.0, 'hand': 20.0}}


def corr_leg2_tight(paths, shift, W, t, leg=1, q_now=None, t_start=None, **kw):
    r = corr_wide(paths, shift, W, t, leg, q_now, t_start)
    if leg == 2:
        r['margins_mm'] = {'part_y+': 0.47, 'part_y-': 20.0, 'part_z-': 20.0, 'hand': 20.0}   # leg 2 refused by rule
    return r


REC = {'x': -0.445, 'y': -0.067, 'z': 0.0, 'yaw': 0.2356, 'attitude': 'fused', 'sigma': 0.002, 't': 30.7}
SH = [0.0] * 6
TWO = dict(a_mm=2.0, b_mm_s=2.0, body_mm=((1e-9,) * 3,) * 2, lag_mm=(1e-9,) * 3)
PO = lambda t: dict(t=t, joints={'waist_pitch_joint': 0.005})      # joints of the picture taken at t
EST = RC.RUN_SLOTS["W_ESTIMATE_TICKS"] / 1000.0
PIC = 32.0 - EST


def connection(corr=corr_wide, flag=True):
    c = RC.make_connection(plan_stub, corr, flag=flag, drift=TWO)
    c.flow.base_shift = [0.0] * 6
    c.takeover(30.64)
    c.rest(30.64, 31.0, REC)
    c.plan(31.0, REC, None)
    return c


class ConnectionCases(unittest.TestCase):
    def test_flag_off_refuses_to_build(self):
        with self.assertRaises(RuntimeError):
            RC.make_connection(plan_stub, corr_wide, flag=False)

    def test_full_sequence_leg1_then_stop_image_and_leg2_done(self):
        c = connection()
        self.assertTrue(c.picture(32.0, 'W', SH, PIC, PO(PIC)))
        self.assertTrue(c.correct(32.0))
        self.assertTrue(c.entry_done(34.5, [0.0] * 8))
        self.assertEqual(c.state, 'stop_image')
        self.assertTrue(c.picture_stop(35.0, 'W2', SH, 35.0 - EST, PO(35.0 - EST)))
        self.assertTrue(c.correct_stop(35.0))
        self.assertEqual(c.state, 'done')

    def test_picture_without_time_stamp_is_refused_by_name_on_both_legs(self):
        c = connection()
        self.assertFalse(c.picture(32.0, 'W', SH, None, PO(PIC)))
        self.assertEqual(c.state, 'refused'); self.assertIn('picture time stamp missing', c.reason)
        d = connection()
        self.assertTrue(d.picture(32.0, 'W', SH, PIC, PO(PIC))); self.assertTrue(d.correct(32.0))
        self.assertTrue(d.entry_done(34.5, [0.0] * 8))
        self.assertFalse(d.picture_stop(35.0, 'W2', SH, None, PO(PIC)))
        self.assertEqual(d.state, 'refused'); self.assertIn('picture time stamp missing', d.reason)

    def test_joints_must_be_those_of_the_picture(self):
        """Missing, empty or from another moment (one tick is enough, nan too): refused by name on both legs, correct() is not called."""
        for name, posture in (('joints of the picture missing', None), ('joints of the picture missing', {}), ('joints of the picture missing', dict(t=PIC, joints={})), ('joints of the picture missing', dict(joints={'a': 0.})),
                              ('old posture', PO(PIC - 0.001)), ('old posture', PO(PIC + 0.001)), ('old posture', PO(float('nan')))):
            asked = []
            corr = lambda *a, **k: asked.append(1) or corr_wide(*a, **k)
            c = connection(corr); self.assertFalse(c.picture(32.0, 'W', SH, PIC, posture)); self.assertEqual((c.state, asked), ('refused', [])); self.assertIn(name, c.reason)
            d = connection(corr); self.assertTrue(d.picture(32.0, 'W', SH, PIC, PO(PIC))); self.assertTrue(d.correct(32.0)); self.assertTrue(d.entry_done(34.5, [0.0] * 8))
            old = None if posture is None else dict(posture, t=35.0 - EST + (posture['t'] - PIC)) if 't' in posture else posture
            self.assertFalse(d.picture_stop(35.0, 'W2', SH, 35.0 - EST, old)); self.assertEqual((d.state, len(asked)), ('refused', 1)); self.assertIn(name, d.reason)

    def test_correct_gets_the_joints_of_its_own_picture(self):
        got = []
        c = connection(lambda *a, posture=None, **k: got.append(posture['t']) or corr_wide(*a, **k))
        c.picture(32.0, 'W', SH, PIC, PO(PIC)); c.correct(32.0); c.entry_done(34.5, [0.0] * 8); c.picture_stop(35.0, 'W2', SH, 35.0 - EST, PO(35.0 - EST)); c.correct_stop(35.0)
        self.assertEqual((c.state, got), ('done', [PIC, 35.0 - EST]))

    def test_numbers_of_the_drift_rule_are_needed(self):
        with self.assertRaisesRegex(ValueError, 'are needed, no default'): RC.make_connection(plan_stub, corr_wide, flag=True)
        with self.assertRaisesRegex(ValueError, 'body_mm must be above 0'): RC.make_connection(plan_stub, corr_wide, flag=True, drift=dict(TWO, body_mm=((1., 1., 1.), (1., 0., 1.))))

    def test_leg2_refusal_ends_by_name_and_keeps_the_rule(self):
        c = connection(corr=corr_leg2_tight)
        self.assertTrue(c.picture(32.0, 'W', SH, PIC, PO(PIC))); self.assertTrue(c.correct(32.0))
        self.assertTrue(c.entry_done(34.5, [0.0] * 8))
        self.assertTrue(c.picture_stop(35.0, 'W2', SH, 35.0 - EST, PO(35.0 - EST)))
        self.assertFalse(c.correct_stop(35.0)); self.assertEqual(c.state, 'stop_image')                    # one new picture
        self.assertTrue(c.picture_stop(35.5, 'W2', SH, 35.5 - EST, PO(35.5 - EST)))
        self.assertFalse(c.correct_stop(35.5))
        self.assertEqual(c.state, 'refused'); self.assertIn('drift rule (leg 2)', c.reason)


    def test_guard_alarm_back_out_arrival_retry_and_correction(self):
        c = connection()
        self.assertTrue(c.picture(32.0, 'W', SH, PIC, PO(PIC))); self.assertTrue(c.correct(32.0))
        self.assertTrue(c.guard(32.5, True))                       # entry alarm: back out once
        self.assertEqual(c.state, 'back_out')
        self.assertTrue(c.arrived_waiting_point(33.0))
        self.assertEqual(c.state, 'stage1')
        self.assertTrue(c.picture(33.0, 'W3', SH, 33.0 - EST, PO(33.0 - EST)))
        self.assertTrue(c.correct(33.0))
        self.assertEqual(c.state, 'entry')
        self.assertTrue(c.entry_done(35.5, [0.0] * 8))
        self.assertEqual(c.state, 'stop_image')


if __name__ == '__main__':
    unittest.main()
