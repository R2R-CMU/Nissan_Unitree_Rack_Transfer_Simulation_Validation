"""Picture -> W interface with a FAKE estimator (no wrist fit, no model). The result is handed to the connection the way the flow calls it."""
import unittest

from . import run_b_flow as RBF
from . import run_b_wrist as RW
from . import test_run_b_connection as TC


class FakeEstimator:
    """One job per picture, the interface of wrist_fit_bg.WalkEndJob: start() returns None, poll(now_s) gives None or the result."""
    def __init__(self, result, charged_s):
        self.result, self.charged_s, self.started, self.t0 = result, charged_s, [], None

    def start(self, depth, joints, last, age_s, now_s):
        if self.t0 is not None:
            raise RuntimeError('job already started')
        self.t0 = float(now_s); self.started.append(self.t0)
        return None

    def poll(self, now_s):
        if self.t0 is None:
            raise RuntimeError('poll before start')
        return self.result if float(now_s) - self.t0 >= self.charged_s - 1e-9 else None


OK = dict(ok=True, reason=None, T_wrist_part='W-OK')


class PictureEstimateCases(unittest.TestCase):
    def test_ready_at_the_slot_end_gives_t_now_and_W(self):
        e = FakeEstimator(OK, charged_s=RW.SLOT_S)
        t_now, W = RW.picture_estimate(e, 'depth', 'joints', 'last', 0.0, 32.0)
        self.assertAlmostEqual(t_now, 32.0 + RW.SLOT_S, places=9)
        self.assertEqual(W, 'W-OK')
        self.assertEqual(e.started, [32.0])                      # started at the picture time, not later

    def test_not_ready_at_the_slot_end_is_refused_by_name(self):
        e = FakeEstimator(OK, charged_s=RW.SLOT_S + 0.01)        # 10 ms too late
        with self.assertRaises(RW.WristRefusal) as cm:
            RW.picture_estimate(e, 'depth', 'joints', 'last', 0.0, 32.0)
        self.assertIn('not ready at the slot end', cm.exception.rule)

    def test_estimator_refusal_carries_its_reason(self):
        for reason, kind in (('match 0.71 below the limit', RW.WristRefusal), (None, RW.WristRefusal), ('walk_end failed: ValueError: x', RW.WristError), ('waiting_point failed: KeyError: x', RW.WristError)):      # an exception inside the fit is no refusal
            e = FakeEstimator(dict(ok=False, reason=reason, T_wrist_part=None), charged_s=RW.SLOT_S)
            with self.assertRaises((RW.WristRefusal, RW.WristError)) as cm:
                RW.picture_estimate(e, 'depth', 'joints', 'last', 0.0, 32.0)
            self.assertIs(type(cm.exception), kind); self.assertIn(reason or 'no reason given', str(cm.exception))
        self.assertFalse(issubclass(RW.WristError, RW.WristRefusal))
        e = FakeEstimator(OK, charged_s=RW.SLOT_S); e.start('d', 'j', 'l', 0., 0.)                       # the job itself fails: an error, too
        with self.assertRaisesRegex(RW.WristError, 'job error: RuntimeError: job already started'): RW.picture_estimate(e, 'depth', 'joints', 'last', 0.0, 32.0)

    def test_record_holds_load_and_compute_time(self):
        rec = []
        RW.picture_estimate(FakeEstimator(dict(OK, compute_s=0.3, charged_s=RW.SLOT_S), RW.SLOT_S), 'd', 'j', 'last', 0.0, 32.0, record=rec)
        self.assertEqual(rec[0]['outcome'], 'ok'); self.assertEqual(rec[0]['compute_s'], 0.3); self.assertIn('load_1min', rec[0])

    def test_missing_picture_time_is_refused(self):
        with self.assertRaises(RW.WristRefusal):
            RW.picture_estimate(FakeEstimator(OK, RW.SLOT_S), 'd', 'j', 'last', 0.0, None)

    def test_result_goes_to_the_connection_with_the_picture_stamp(self):
        c = TC.connection()
        pic = 32.0 - RW.SLOT_S                                   # the picture was taken one slot before the image
        t_now, W = RW.picture_estimate(FakeEstimator(OK, RW.SLOT_S), 'd', 'j', 'last', 0.0, pic)
        self.assertAlmostEqual(t_now, 32.0, places=9)
        self.assertTrue(c.picture(t_now, W, TC.SH, pic, TC.PO(pic)))
        self.assertEqual(c.state, 'correct')

if __name__ == '__main__':
    unittest.main()
