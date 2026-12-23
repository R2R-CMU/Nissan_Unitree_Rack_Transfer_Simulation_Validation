"""Run B planner adapter: call conversion, refusal translation, grasp_links required, t_start rounding, release hash.
slot_plan is replaced by a fake module passed as sp= (no planner file, no model)."""
import types
import unittest

import numpy as np

from . import run_b_flow as RBF
from . import run_b_planner as RBP


class FakePathRefusal(Exception):
    def __init__(self, rule, body_pair=None):
        super().__init__(rule)
        self.rule = rule
        self.body_pair = body_pair


class Recorder:
    calls = []
    fail = None


class FakeGeo:
    def __init__(self, model, links):
        if links == ['bad']:
            raise FakePathRefusal('missing input', 'grasp_links')
        Recorder.calls.append(('geo', list(links)))


def fake_plan_nominal(geo, q, posture, pos, quat, W):
    Recorder.calls.append(('plan', q.shape, posture, np.asarray(pos, float).dtype.str))
    if Recorder.fail:
        raise FakePathRefusal(Recorder.fail, ('own', 'link'))
    return {'path': {'pelvis_pos': [0.1, 0.2, 0.3], 'pelvis_quat': [1.0, 0.0, 0.0, 0.0], 'name': 'nom'},
            'planning_ticks': 8000, 'wall_ms': 12.5}


def fake_correct(path, base_shift, W, t_image, leg=1, q_now=None, posture=None, still_s=None, t_start=None):
    Recorder.calls.append(('correct', leg, still_s, t_start, None if q_now is None else len(q_now), posture))
    if Recorder.fail:
        raise FakePathRefusal(Recorder.fail, ('part_y+', 'wall'))
    return dict(path='P', planning_ticks=1000, t_to_x0_s=1.5, t_to_stop_s=3.0, t_to_stop_end_s=5.5,
                margins_mm={'part_y+': 12.0, 'part_y-': 13.0, 'part_z-': 14.0, 'hand': 9.0}, wall_ms=3.0)


def fake_sp():
    m = types.SimpleNamespace()
    m.PathRefusal = FakePathRefusal
    m.Geometry = FakeGeo
    m.plan_nominal = fake_plan_nominal
    m.correct = fake_correct
    m.CORRECT_TICKS = RBF.CORRECT_TICKS
    return m


PLAN_STATE = {'q_start': [0.0] * 8, 'posture': {'waist_yaw': 0.0}, 'pelvis_pos': [0, 0, 0.8], 'pelvis_quat': [1, 0, 0, 0]}


class PlannerAdapter(unittest.TestCase):
    def setUp(self):
        Recorder.calls[:] = []; Recorder.fail = None

    def test_grasp_links_are_required(self):
        with self.assertRaises(RBF.PathRefusal) as cm:
            RBP.make_planner(None, [], sp=fake_sp())
        self.assertEqual(cm.exception.rule, 'missing input')

    def test_plan_and_correct_calls_and_outputs(self):
        plan, corr = RBP.make_planner(None, ('right_hand_thumb_2_link', 'right_hand_index_1_link'), sp=fake_sp())
        self.assertEqual(Recorder.calls[0], ('geo', ['right_hand_thumb_2_link', 'right_hand_index_1_link']))
        p = plan(PLAN_STATE, np.eye(4))
        self.assertEqual(p['planning_ticks'], 8000); self.assertEqual(p['pelvis_pos'], [0.1, 0.2, 0.3])
        self.assertEqual(p['wall_ms'], 12.5)
        c = corr(p, [0.0] * 6, np.eye(4), 30.6, leg=2, q_now=[0.0] * 8, t_start=31.6)
        call = Recorder.calls[-1]
        self.assertEqual(call[1], 2); self.assertEqual(call[2], RBF.STOP_HOLD_S)     # the planned standstill
        self.assertEqual(call[4], 8)                                                 # q_now passed for leg 2
        self.assertEqual(call[5], {'waist_yaw': 0.0})                                # the plan's posture for leg 2
        self.assertEqual(c['margins_mm']['hand'], 9.0); self.assertEqual(c['t_to_stop_end_s'], 5.5); self.assertEqual(c['wall_ms'], 3.0)

    def test_t_start_is_required(self):
        plan, corr = RBP.make_planner(None, ['right_hand_thumb_2_link'], sp=fake_sp())
        p = plan(PLAN_STATE, np.eye(4))
        with self.assertRaises(RBF.PathRefusal) as cm:
            corr(p, [0.0] * 6, np.eye(4), 30.6)
        self.assertEqual(cm.exception.rule, 'missing input')

    def test_t_start_rounds_up_to_the_next_10_ms_tick(self):
        plan, corr = RBP.make_planner(None, ['x'], sp=fake_sp())
        p = plan(PLAN_STATE, np.eye(4))
        corr(p, [0.0] * 6, np.eye(4), 30.6, t_start=31.601)
        self.assertAlmostEqual(Recorder.calls[-1][3], 31.61, places=9)
        corr(p, [0.0] * 6, np.eye(4), 30.6, t_start=31.60)                # exact tick stays exact
        self.assertAlmostEqual(Recorder.calls[-1][3], 31.60, places=9)
        self.assertEqual(RBP.ceil_tick(31.6), RBP.ceil_tick(31.6 + 1e-12))

    def test_planner_refusal_becomes_a_flow_refusal_by_name(self):
        plan, corr = RBP.make_planner(None, ['x'], sp=fake_sp())
        Recorder.fail = 'own_links'
        with self.assertRaises(RBF.PathRefusal) as cm:
            plan(PLAN_STATE, np.eye(4))
        self.assertEqual(cm.exception.rule, 'own_links')

    def test_planner_slot_must_equal_the_flow_slot(self):
        sp = fake_sp(); sp.CORRECT_TICKS = RBF.CORRECT_TICKS - 1
        with self.assertRaises(RBF.PathRefusal) as cm:
            RBP.make_planner(None, ['x'], sp=sp)
        self.assertEqual(cm.exception.rule, 'planner slot differs')

    def test_loader_refuses_bytes_that_are_not_the_pinned_release_and_runs_nothing(self):
        data = b"raise RuntimeError('executed')\n"                      # if this ran, the test would fail with RuntimeError
        with self.assertRaises(RBF.PathRefusal) as cm:
            RBP.load_checked(data, '/some/origin/slot_plan.py')
        self.assertEqual(cm.exception.rule, 'planner not released')

    def test_loader_refuses_a_missing_planner_file_by_name(self):
        from unittest import mock
        with mock.patch('importlib.util.find_spec', return_value=None):
            with self.assertRaises(RBF.PathRefusal) as cm:
                RBP._load_sp()
        self.assertEqual(cm.exception.rule, 'planner not released')
        self.assertIn('missing', cm.exception.body_pair if isinstance(cm.exception.body_pair, str) else str(cm.exception.body_pair))

    def test_release_hash_refuses_another_file(self):
        with self.assertRaises(RBF.PathRefusal) as cm:
            RBP.check_release(b'not the released planner')
        self.assertEqual(cm.exception.rule, 'planner not released')
        self.assertEqual(len(RBP.PINNED_SHA256), 64)


if __name__ == '__main__':
    unittest.main()
