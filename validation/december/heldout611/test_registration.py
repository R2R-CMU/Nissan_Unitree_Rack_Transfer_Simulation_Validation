"""Unit tests of the held-out registration machinery (no physics).
Run: python -B -m unittest discover -s validation/december/heldout611 -p 'test_*.py'"""
import argparse, json, os, sys, tempfile, unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import driver, registration as regmod, make_heldout_draws as mk   # noqa: E402

V2 = 'validation/december/heldout_v2/registration.json'
GRID = [f'S{i}:{n}' for n in range(641, 646) for i in range(13, 25)]


def args(**kw):
    base = dict(runs=GRID, draws='heldout', redraws=2, threshold_mm=4.94, heldout=True, relook=True, index_clear=0.005)
    base.update(kw)
    return argparse.Namespace(**base)


def v2_as_registered():
    # heldout_v2 ran (19 Dec) and is in registration.SPENT, so the driver refuses it. The plan, refusal and analyze checks
    # below exercise the registered rules as they stood before the run; the spent refusal itself is tested separately.
    return dict(regmod.load(V2), _spent=False)


class Registration(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.old = os.environ.get('TRIM_RUNS')
        os.environ['TRIM_RUNS'] = self.tmp.name
        self.drv = driver.Driver('t', dict(threshold_mm=4.94, redraws=2, lanes=1, min_free_gb=0, heldout=True, revision=None,
                                           relook=True, index_clear=0.005, palm_n_frames=12))

    def tearDown(self):
        if self.old is None:
            os.environ.pop('TRIM_RUNS', None)
        else:
            os.environ['TRIM_RUNS'] = self.old
        self.tmp.cleanup()

    def test_known_registrations_pinned(self):
        regs = regmod.all_known()
        self.assertEqual(regs['heldout611']['status'], 'spent')
        self.assertEqual(regs['heldout_v2']['status'], 'registered')
        self.assertEqual(regs['heldout_v2']['engine_seeds'], [641, 642, 643, 644, 645])
        self.assertIs(regs['heldout_v2']['relook'], True)
        self.assertEqual(regs['heldout_v2']['index_clear'], 0.005)

    def test_draw_lists_verify_and_disjoint(self):
        for name in ('heldout611', 'heldout_v2'):
            d = json.loads(mk.LISTS[name]['out'].read_text())['draws']
            self.assertEqual(d, mk.build(name))
            mk.verify(d, mk.LISTS[name]['prior'])
        old = {s for d in mk.build('heldout611') for s in driver.seeds_of(d)}
        new = {s for d in mk.build('heldout_v2') for s in driver.seeds_of(d)}
        self.assertFalse(old & new)

    def test_reserved_covers_both_lists(self):
        self.assertTrue({611, 615, 641, 645} <= driver.RESERVED_ENGINE_SEEDS)
        for d in (80000, 90790, 85000, 95790):
            self.assertTrue(driver.reserved_draw(d))
        self.assertFalse(driver.reserved_draw(60000))

    def test_heldout_v2_plan_ok(self):
        plan = self.drv.make_plan(args(), v2_as_registered())
        self.assertEqual(len(plan['runs']), 60)
        self.assertEqual(plan['runs'][0]['draws'], [85000, 85010, 85020])
        self.assertEqual((plan['relook'], plan['index_clear'], plan['registration']['name']), (True, 0.005, 'heldout_v2'))
        self.assertTrue(all(plan['ancestry'].values()) and set(driver.REQUIRED_ANCESTORS) <= set(plan['ancestry']))
        self.assertEqual(plan['engine_env']['TRIM_RELOOK'], '1')
        self.assertEqual(set(plan['engine_env']), set(driver.STRIPPED_ENV))

    def test_heldout_v2_refusals(self):
        cases = [(dict(relook=False), '--relook is missing'), (dict(index_clear=0.004), '--index-clear 0.004'),
                 (dict(index_clear=0.), '--index-clear 0.0'), (dict(runs=[r.replace(':64', ':61') for r in GRID]), 'full grid'),
                 (dict(runs=GRID[:12]), 'full grid'), (dict(draws='80000-80020'), '--draws heldout'),
                 (dict(draws='85000-85020'), '--draws heldout'), (dict(threshold_mm=5.0), '--threshold-mm'),
                 (dict(redraws=1), '--redraws')]
        for kw, msg in cases:
            with self.subTest(kw=kw):
                with self.assertRaisesRegex(SystemExit, msg):
                    self.drv.make_plan(args(**kw), v2_as_registered())

    def test_heldout_needs_registration_and_spent_refused(self):
        with self.assertRaisesRegex(SystemExit, 'needs --registration'):
            self.drv.make_plan(args(), None)
        with self.assertRaisesRegex(SystemExit, 'spent'):
            self.drv.make_plan(args(runs=[r.replace(':64', ':61') for r in GRID], relook=False, index_clear=0.),
                               regmod.load('heldout611'))

    def test_heldout_v2_spent_refused(self):
        self.assertIn('heldout_v2', regmod.SPENT)
        with self.assertRaisesRegex(SystemExit, 'spent'):
            self.drv.make_plan(args(), regmod.load(V2))

    def test_dev_refusals(self):
        cases = [(dict(runs=['S14:641']), 'reserved'), (dict(runs=['S14:611']), 'reserved'),
                 (dict(draws='85000,85010,85020'), 'RESERVED_SEEDS'), (dict(draws='80000,80010,80020'), 'RESERVED_SEEDS'),
                 (dict(draws='83000,83010,83020'), 'RESERVED_SEEDS'),     # 83000 + 2000 = 85000: shares derived seeds
                 (dict(draws='heldout'), 'needs --heldout')]
        for kw, msg in cases:
            base = dict(runs=['S14:7'], draws='60000,60010,60020', heldout=False)
            base.update(kw)
            with self.subTest(kw=kw):
                with self.assertRaisesRegex(SystemExit, msg):
                    self.drv.make_plan(args(**base), None)
        with self.assertRaisesRegex(SystemExit, 'only for --heldout'):
            self.drv.make_plan(args(runs=['S14:7'], draws='60000,60010,60020', heldout=False), regmod.load(V2))

    def test_dev_plan_ok(self):
        plan = self.drv.make_plan(args(runs=['S14:7'], draws='60000,60010,60020', heldout=False), None)
        self.assertIsNone(plan['registration'])
        self.assertEqual(plan['runs'][0]['draws'], [60000, 60010, 60020])

    def test_pinned_blobs(self):
        reg = v2_as_registered()
        self.assertEqual(set(reg['pinned_blobs']), {'trimstack/policy.py', 'trimstack/motion.py', 'trimstack/engine.py'})
        self.assertTrue(all(regmod.blob_checks(reg).values()))
        # gate-1 code before Amendment 8 (policy.py at cecb9999 lacks the re-look) must fail the pin
        self.assertFalse(all(regmod.blob_checks(reg, 'cecb999904a12251c7044473e3162739a3ee4a02').values()))
        bad = dict(reg, pinned_blobs=dict(reg['pinned_blobs'], **{'trimstack/policy.py': '0' * 40}))
        with self.assertRaisesRegex(SystemExit, 'pinned blobs'):
            driver.check_registration(bad, [(r.split(':')[0], int(r.split(':')[1])) for r in GRID], 'heldout', 2, 4.94, True, 0.005)

    def test_analyze_registration_checks(self):
        import analyze
        reg = v2_as_registered()
        plan = self.drv.make_plan(args(), reg)
        env = dict(plan['engine_env'])
        recs = [dict(run_id='x', engine_cmd=['e'], engine_env=env), dict(run_id='y'), dict(run_id=None)]
        c = analyze.registration_checks([plan], reg, recs)
        self.assertTrue(all(c.values()), c)
        leaked = dict(env, TRIM_PAD_MODE='soft')
        self.assertFalse(analyze.registration_checks([plan], reg, [dict(run_id='x', engine_cmd=['e'], engine_env=leaked)])['records_engine_env_exact'])
        extra = dict(env, TRIM_OTHER=None)
        self.assertFalse(analyze.registration_checks([plan], reg, [dict(engine_cmd=['e'], engine_env=extra)])['records_engine_env_exact'])
        with self.assertRaisesRegex(SystemExit, 'pins no implementation'):
            driver.check_registration(dict(reg, pinned_blobs={}), [(r.split(':')[0], int(r.split(':')[1])) for r in GRID], 'heldout', 2, 4.94, True, 0.005)
        old = dict(plan, revision='cecb999904a12251c7044473e3162739a3ee4a02')
        c = analyze.registration_checks([old], reg, recs)
        self.assertFalse(c['revision_ancestry_recomputed'] or c['revision_pinned_blobs'])

    def test_tampered_registration_refused(self):
        p = Path(self.tmp.name) / 'r.json'
        p.write_text((regmod.REPO / V2).read_text().replace('0.005', '0.004'))
        with self.assertRaisesRegex(SystemExit, 'not a known registration'):
            regmod.load(p)


if __name__ == '__main__':
    unittest.main()
