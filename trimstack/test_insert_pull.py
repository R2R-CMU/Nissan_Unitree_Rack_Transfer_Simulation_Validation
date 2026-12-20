"""Dev flag insert_pull (default off): a longer shelf-supported pull on insert-mode slots only.
Run: python -m unittest trimstack.test_insert_pull"""
import unittest
from pathlib import Path
import numpy as np
from .job import ROOT
from .motion import Pick, INSERT_PULL_MAX_M, INSERT_PULL_MIN_M
from .policy import settings_for, Controller


class TestInsertPullSettings(unittest.TestCase):
    def test_default_off_and_not_recorded(self):
        self.assertEqual(set(settings_for({})), {'relook', 'relook_max', 'index_clear'})
        self.assertEqual(set(settings_for({'insert_pull': None})), {'relook', 'relook_max', 'index_clear'})

    def test_recorded_when_set(self):
        self.assertEqual(settings_for({'insert_pull': .2})['insert_pull'], .2)

    def test_settings_refuse_out_of_range(self):
        for bad in (0., INSERT_PULL_MIN_M - .01, INSERT_PULL_MAX_M + .01, float('nan')):
            with self.assertRaises(ValueError):
                settings_for({'insert_pull': bad})


class TestInsertPullPick(unittest.TestCase):
    def test_out_of_range_refused_on_every_slot(self):
        for slot in ('S01', 'S25', 'S13'):
            for bad in (INSERT_PULL_MIN_M - .01, INSERT_PULL_MAX_M + .01, float('nan')):
                with self.assertRaises(ValueError):
                    Pick(ROOT, slot, None, [], insert_pull_m=bad)
                with self.assertRaises(ValueError):
                    Pick(ROOT, slot, None, [], pull_m=.1, insert_pull_m=bad)

    def test_explicit_pull_overrides_flag(self):
        p = Pick(ROOT, 'S01', None, [], pull_m=.1, insert_pull_m=.2)
        self.assertEqual(p.pull_m, .1)
        self.assertFalse(p.arm.fine_pull)

    def test_pull_distance_insert_slot_only(self):
        for slot in ('S01', 'S25'):                       # part2 and part3, insert mode
            p = Pick(ROOT, slot, None, [], insert_pull_m=.2)
            self.assertTrue(p.arm.fine_pull)
            self.assertEqual(p.pull_m, .2)
            self.assertEqual(Pick(ROOT, slot, None, []).pull_m, .085)
            self.assertFalse(Pick(ROOT, slot, None, []).arm.fine_pull)
        base = Pick(ROOT, 'S13', None, []).pull_m        # part1, hang: unaffected
        on = Pick(ROOT, 'S13', None, [], insert_pull_m=.2)
        self.assertFalse(on.arm.fine_pull)
        self.assertEqual(on.pull_m, base)

    def test_withdraw_waypoints(self):
        """Flag off: 12 withdraw waypoints over 0.95 s. Flag on: waypoints at most 10 mm apart."""
        def tail(fine, pull):
            arm = Pick(ROOT, 'S01', None, []).arm
            arm.fine_pull, arm.sling, arm.pitch, arm.dy = fine, False, 0., 0.
            targets = []
            arm.solve = lambda q, p, R: (targets.append(np.array(p)), q)[1]
            arm.bank = lambda track, masses=None, points=None: (np.asarray(track), np.zeros(1), points)
            path = arm._tail(np.zeros(50), np.zeros(50), np.zeros(3), np.eye(3), np.zeros(3),
                             {'mass_kg': .23}, {}, .004, pull)
            seen = {name: (seconds, len(a)) for name, seconds, a, *_ in path}
            wd = np.array(targets[-seen['withdraw'][1]:])
            return seen, np.abs(np.diff(wd[:, 0])).max()
        self.assertEqual(tail(False, .085)[0]['withdraw'], (.95, 12))
        self.assertEqual(tail(True, .085)[0]['withdraw'], (.95, 12))
        on, step = tail(True, .25)
        self.assertLessEqual(step, .01 + 1e-12)
        self.assertAlmostEqual(on['withdraw'][0], .25/.09)


class TestControllerPlumbing(unittest.TestCase):
    def test_setting_reaches_pick(self):
        import trimstack.policy as P
        lib = {'count': 0, 'candidates': []}
        self.assertIsNone(Controller(ROOT, {'source': 'S01'}, lib).insert_pull)
        c = Controller(ROOT, {'source': 'S01'}, lib, settings=settings_for({'insert_pull': .2}))
        self.assertEqual(c.insert_pull, .2)
        # the planning call in Controller.observe forwards the setting
        self.assertIn('insert_pull_m=self.insert_pull', Path(P.__file__).read_text())


class TestDriverGuard(unittest.TestCase):
    def test_gate_driver_rejects_insert_pull(self):
        # Importing driver.py checks the shas of its frozen draw and registration files (SystemExit on mismatch),
        # so an edit to those files shows up here as an error, not a failure.
        import importlib.util, json, sys, tempfile
        here = Path(__file__).resolve().parents[1] / 'validation' / 'december' / 'heldout611'
        saved_path = list(sys.path)
        saved_mods = {k: sys.modules.get(k) for k in ('registration',)}
        try:
            spec = importlib.util.spec_from_file_location('heldout611_driver', here / 'driver.py')
            driver = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(driver)
        finally:
            sys.path[:] = saved_path
            for k, v in saved_mods.items():
                if v is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = v
        msg = 'config has dev flag insert_pull'
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            base = {'slot': 'S13', 'seed': 1}
            for cfg, expect in ((base, False), (dict(base, insert_pull=.2), True)):
                (run / 'config.json').write_text(json.dumps(cfg))
                (run / 'order.json').write_text(json.dumps({'config': cfg}))
                (run / 'inhand_calibration.json').write_text('{}')
                bad, _ = driver.assert_run(run, run / 'inhand_calibration.json', 'S13', 1)
                self.assertEqual(msg in bad, expect)


if __name__ == '__main__':
    unittest.main()
