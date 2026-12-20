"""Waist search for the destination insert (InsertPlanner.plan_waist_search, development, default off).

Always runs: the option is off by default, transfer_place.plan_insert dispatches on it, and the waist candidate grid
stays inside the waist limits in a fixed order.

Planner calls (need the same environment as test_transfer_settings.PlannerCall, otherwise skipped with the reason):
  TRIM_ROOT, TRIM_HOLD_RUN, TRIM_CANDIDATE_LIB, TRIM_CANDIDATE_ID
They check that the default path is unchanged (the option on gives the same bytes at the nominal base, where the
configured torso pair plans), and that the search plans a base offset the configured pair cannot (lateral +100 mm with
the settled-stand tilt, pitch -1.9 deg and roll +1.0 deg), within the model's waist limits and deterministically.
No workstation paths are written in this file. Development; gate pending.
Run: python -m unittest trimstack.test_insert_waist_search
"""
import json
import os
import pathlib
import types
import unittest
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation

from trimstack import insert_plan as ip
from trimstack import transfer_place as tp


class _FakePlanner:
    calls = []

    def __init__(self, root, slot, base, **kw):
        self.arm = types.SimpleNamespace(order=np.arange(3))
        self.report = {}

    def plan(self, *a, **kw):
        _FakePlanner.calls.append('plan')
        return ['plan']

    def plan_waist_search(self, *a, **kw):
        _FakePlanner.calls.append('plan_waist_search')
        return ['search']


class OptionWiring(unittest.TestCase):
    def test_default_off(self):
        if os.environ.get('TRIM_PLACE_WAIST_SEARCH') is None:
            self.assertFalse(tp.WAIST_SEARCH)

    def test_dispatch(self):
        _FakePlanner.calls = []
        with mock.patch.object(ip, 'InsertPlanner', _FakePlanner), mock.patch.object(tp, 'WAIST_SEARCH', False):
            tp.plan_insert('root', np.zeros(7), np.eye(4), np.zeros(43), {}, np.arange(3))
            tp.plan_insert('root', np.zeros(7), np.eye(4), np.zeros(43), {}, np.arange(3), waist_search=True)
        with mock.patch.object(ip, 'InsertPlanner', _FakePlanner), mock.patch.object(tp, 'WAIST_SEARCH', True):
            tp.plan_insert('root', np.zeros(7), np.eye(4), np.zeros(43), {}, np.arange(3))
            tp.plan_insert('root', np.zeros(7), np.eye(4), np.zeros(43), {}, np.arange(3), waist_search=False)
        self.assertEqual(_FakePlanner.calls, ['plan', 'plan_waist_search', 'plan_waist_search', 'plan'])


class WaistGrid(unittest.TestCase):
    def setUp(self):
        lo, hi = np.array([-2.618, -.52, -.52]), np.array([2.618, .52, .52])
        self.lim = (lo + ip.WAIST_MARGIN_RAD, hi - ip.WAIST_MARGIN_RAD)
        self.stub = types.SimpleNamespace(_waist_limits=lambda: self.lim)

    def grid(self, centre, offsets):
        return ip.InsertPlanner._waist_grid(self.stub, centre, offsets)

    def test_within_limits_unique_and_centre_first(self):
        for centre, offs in (((-.2, 0., 0.), ip.WAIST_ALIGN_OFFSETS), ((.85, .3, .4), ip.WAIST_END_OFFSETS)):
            g = self.grid(centre, offs)
            self.assertTrue(np.allclose(g[0], centre))
            for w in g:
                self.assertTrue(np.all(w >= self.lim[0] - 1e-12) and np.all(w <= self.lim[1] + 1e-12))
            self.assertEqual(len({tuple(np.round(w, 6)) for w in g}), len(g))

    def test_deterministic_order(self):
        a = self.grid((.85, .3, .4), ip.WAIST_END_OFFSETS)
        b = self.grid((.85, .3, .4), ip.WAIST_END_OFFSETS)
        self.assertTrue(all(np.array_equal(x, y) for x, y in zip(a, b)) and len(a) == len(b))

    def test_clipped_duplicates_dropped(self):
        g = self.grid((0., .5, 0.), ((0.,), (0., .1, .2), (0.,)))
        self.assertEqual(len(g), 1)            # 0.5, 0.6 and 0.7 all clip to the roll limit
        self.assertAlmostEqual(g[0][1], self.lim[1][1])


def _digest(segs):
    import hashlib
    h = hashlib.sha256()
    for n, s, a, f in segs:
        h.update(n.encode())
        h.update(repr(float(s)).encode())
        h.update(np.ascontiguousarray(a).tobytes())
        h.update(np.ascontiguousarray(f).tobytes())
    return h.hexdigest()


class PlannerSearch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        need = ['TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB', 'TRIM_CANDIDATE_ID']
        missing = [k for k in need if not os.environ.get(k)]
        if missing:
            raise unittest.SkipTest('planner call needs environment: ' + ', '.join(missing))
        hold = pathlib.Path(os.environ['TRIM_HOLD_RUN'])
        if not (hold / 'trajectory.npz').exists():
            raise unittest.SkipTest('recorded hold not found at TRIM_HOLD_RUN (no trajectory.npz)')
        import mujoco as mj
        from trimstack.engine import model, scene_for
        cls.root = os.environ['TRIM_ROOT']
        z = np.load(hold / 'trajectory.npz', allow_pickle=True)
        cls.qf = np.asarray(z['final_qpos'], float)
        m = model(scene_for('S15', 'standard', True, cls.root))
        d = mj.MjData(m)
        d.qpos[:] = cls.qf
        mj.mj_kinematics(m, d)

        def pose(body):
            T = np.eye(4)
            T[:3, :3] = d.xmat[m.body(body).id].reshape(3, 3)
            T[:3, 3] = d.xpos[m.body(body).id]
            return T
        cls.T_wrist_part = np.linalg.inv(pose('right_wrist_yaw_link')) @ pose('part_S15')
        cands = json.loads(pathlib.Path(os.environ['TRIM_CANDIDATE_LIB']).read_text())['candidates']
        cls.cand = next((c for c in cands if c['id'] == os.environ['TRIM_CANDIDATE_ID']), None)
        if cls.cand is None:
            raise unittest.SkipTest('TRIM_CANDIDATE_ID not in the candidate library')

    def planner(self, base):
        return ip.InsertPlanner(self.root, 'D01', base, torso_align=np.array([-0.2, 0., 0.]),
                                torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')

    def q_hold(self):
        q = np.zeros(50)
        q[7:50] = self.qf[7:50]
        return q

    @staticmethod
    def tilted_base(lateral_m):
        """Nominal dock (b 0.51 m, lateral 0.0725 m) plus a lateral offset, with the settled-stand tilt."""
        q = Rotation.from_euler('ZYX', [0., np.radians(-1.9), np.radians(1.0)]).as_quat()
        return np.array([-0.51, 0.0725 + lateral_m, tp.PLACE_BASE_Z, q[3], q[0], q[1], q[2]])

    def test_nominal_unchanged_with_option_on(self):
        base = tp.base_estimate(0.51, 0.0725, 0.0)
        order = self.planner(base).arm.order
        off, rep_off = tp.plan_insert(self.root, base, self.T_wrist_part, self.qf[7:50], self.cand, order,
                                      waist_search=False)
        on, rep_on = tp.plan_insert(self.root, base, self.T_wrist_part, self.qf[7:50], self.cand, order,
                                    waist_search=True)
        direct = self.planner(base).plan(self.q_hold(), self.T_wrist_part, self.cand, **tp.PLACE_SETTINGS)
        self.assertEqual(_digest(off), _digest(direct))
        self.assertEqual(_digest(on), _digest(off))
        self.assertEqual(rep_on['waist_search']['chosen'], 0)
        self.assertNotIn('waist_search', rep_off)

    def test_search_plans_lateral_offset(self):
        base = self.tilted_base(0.100)
        pl = self.planner(base)
        with self.assertRaises(ip.Unreachable):
            pl.plan(self.q_hold(), self.T_wrist_part, self.cand, **tp.PLACE_SETTINGS)
        segs = pl.plan_waist_search(self.q_hold(), self.T_wrist_part, self.cand, **tp.PLACE_SETTINGS)
        ws = pl.report['waist_search']
        self.assertGreater(ws['chosen'], 0)
        self.assertLessEqual(len(ws['tries']), ip.WAIST_MAX_PLANS)
        lo, hi = pl._waist_limits()
        for key in ('torso_align', 'torso_end'):
            w = np.asarray(pl.report[key])
            self.assertTrue(np.all(w >= lo - 1e-4) and np.all(w <= hi + 1e-4), key)
        # the configured pair is restored on the planner after the search
        self.assertTrue(np.array_equal(pl.torso_align, [-0.2, 0., 0.]) and np.array_equal(pl.torso_end, [0.85, .3, .4]))
        # every planned posture keeps the waist inside the model limits
        for q in pl.report['qpath']:
            self.assertTrue(np.all(np.asarray(q[19:22]) >= lo - 1e-4) and np.all(np.asarray(q[19:22]) <= hi + 1e-4))
        again = self.planner(base).plan_waist_search(self.q_hold(), self.T_wrist_part, self.cand, **tp.PLACE_SETTINGS)
        self.assertEqual(_digest(segs), _digest(again))

    def test_failure_path_restores_state(self):
        pl = self.planner(self.tilted_base(0.100))
        with self.assertRaisesRegex(ip.Unreachable, 'waist search'):
            pl.plan_waist_search(self.q_hold(), self.T_wrist_part, self.cand, max_plans=1, **tp.PLACE_SETTINGS)
        ws = pl.report['waist_search']
        self.assertIsNone(ws['chosen'])
        self.assertEqual(len(ws['tries']), 1)
        self.assertEqual(pl.report['failure'], ws['tries'][0]['failure'])
        self.assertTrue(np.array_equal(pl.torso_align, [-0.2, 0., 0.]) and np.array_equal(pl.torso_end, [0.85, .3, .4]))

    def test_waist_limits_from_model(self):
        pl = self.planner(tp.base_estimate(0.51, 0.0725, 0.0))
        lo, hi = pl._waist_limits()
        names = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')
        rng = np.array([pl.m.joint(n).range for n in names])
        self.assertTrue(np.allclose(lo, rng[:, 0] + ip.WAIST_MARGIN_RAD) and np.allclose(hi, rng[:, 1] - ip.WAIST_MARGIN_RAD))


if __name__ == '__main__':
    unittest.main()
