"""Loaded transfer (D01) station mode: configuration, child environment, per-phase view, store handling and the start path.
Physics is never run: the worker thread is replaced by a recorder. Run with
  <runtime python> -B -m unittest trimstack.test_station_transfer
"""
import json, os, tempfile, unittest
from pathlib import Path
from unittest import mock

from . import transfer_view as tv
from .inhand_calibration import POLICY_KEYS, SCHEMA

_TMP = tempfile.TemporaryDirectory()          # import-time store for job.STORE; station tests repoint station.STORE per test
os.environ.setdefault('TRIM_RUNS', _TMP.name)
from . import station                          # noqa: E402  (after the environment is set)


def make_run(root, name, *, slot='S13', seed=9201, state='review', reason='', events=(), carry=None, audit=True, transfer=True):
    f = Path(root) / name
    f.mkdir(parents=True)
    cfg = dict(slot=slot, seed=seed, backend='native', stock=True, depth=True)
    if transfer:
        cfg['transfer'] = 'D01'
    (f / 'config.json').write_text(json.dumps(cfg))
    s = dict(id=name, state=state, start='2026-12-19T00:00:00.000+00:00', reason=reason,
             order=dict(source=slot, destination='D01', part='part1'),
             events=[dict(t=float(i), phase=p) for i, p in enumerate(events)])
    (f / 'state.json').write_text(json.dumps(s))
    if audit:
        (f / 'audit.json').write_text(json.dumps(dict(passed_transfer=False, stop=reason, carry=carry or {})))
    return f


def docked_carry(ok=True):
    return dict(corridor_dev_ok=ok, base_error=dict(x_m=-0.18, y_m=0.15, yaw_deg=2.2) if not ok else dict(x_m=0.01, y_m=0.0, yaw_deg=0.4),
                fall=False, lost_part=False, clean_carry=True, drift_within_dev_gate=True, drift_max_mm=2.1,
                policy_events=[dict(carry=dict(t=55.9, event='Destination dock ready'))],
                carry_end=dict(events=[[1.5, 'carry walk start']], place=dict(status=None, segments=None)))


CAL_FIELDS = {'schema': SCHEMA, 'procedure': 'test', 'attempts_used': 1, 'qa': {'passed': True}, 'inflation': 1.0,
              'X': [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], 'cov': [[1e-6 if i == j else 0 for j in range(6)] for i in range(6)],
              'wrist_approach_sha': 'x' * 64}


class TransferViewTest(unittest.TestCase):
    def test_config_matches_cli_call(self):
        # engine main: run(folder, dict(slot, backend, seed, depth, profile, stock, walk, solver='stick', inhand_dock, transfer='D01'))
        self.assertEqual(tv.transfer_config('S13', 9201), dict(slot='S13', backend='native', seed=9201, depth=True, profile='standard',
                         stock=True, walk=False, solver='stick', inhand_dock=True, transfer='D01'))

    def test_knobs_match_dev_reference_plus_placement(self):
        self.assertEqual(tv.KNOBS, {'TRIM_CARRY_QPLAN': '1', 'TRIM_LEFT_HOME': '0', 'TRIM_CARRY_REF': 'hold',
                                    'TRIM_CARRY_LOG': '1', 'TRIM_TRANSFER_PLACE': '1'})

    def test_child_env_drops_navigation_and_dev_knobs(self):
        parent = {'PATH': '/bin', 'HOME': '/h', 'PYTHONPATH': '/evil', 'LD_PRELOAD': '/x.so', 'R2R_SECRET_DIR': '/s', 'NAV3_TRACE': '1', 'NAV3_BRAKE_HOLD': '1', 'NAV_DEBUG_LOG': '/x', 'NAV_STARTCHECK_LOG': '1',
                  'TRIM_CARRY_STAND_TEST': '1', 'TRIM_DEST_BRAKE_LEAD': '0.3', 'TRIM_PI_KP': '2', 'TRIM_CHAR': '1', 'TRIM_INSERT_X': '0',
                  'TRIM_TRUTH_PHASES': '1', 'TRIM_INDEX_CLEAR_DEV': '1', 'TRIM_ROOT': '/w', 'TRIM_RUNS': '/r', 'TRIM_MODELS': '/m',
                  'TRIM_REVISION': 'abc', 'TRIM_TRANSFER_CALIBRATION': '/cal.json', 'TRIM_EXTRA_RUNS': '/d'}
        env = tv.transfer_env(parent, '/dl.json')
        self.assertEqual(set(env), set(tv.ENV_BASE) & {'PATH', 'HOME'} | set(tv.KEEP) | set(tv.KNOBS) | {'TRIM_DEST_LOG', 'MUJOCO_GL', 'OMP_NUM_THREADS'})
        self.assertNotIn('PYTHONPATH', env)
        self.assertNotIn('LD_PRELOAD', env)
        self.assertEqual(env['TRIM_DEST_LOG'], '/dl.json')
        self.assertEqual((env['MUJOCO_GL'], env['OMP_NUM_THREADS'], env['PATH']), ('egl', '1', '/bin'))
        self.assertEqual(env['TRIM_ROOT'], '/w')

    def test_slots_follow_inventory_not_a_list(self):
        class Inv:
            available = {'S01': 'part2', 'S13': 'part1', 'S14': 'part1', 'S25': 'part3'}
            def next(self, src):
                dest = {'part1': 'D01', 'part2': 'D01', 'part3': 'D13'}[self.available[src]]
                return dict(source=src, destination=dest, part=self.available[src])
        self.assertEqual(tv.transfer_slots(Inv()), ['S13', 'S14'])

    def test_docked_claim_with_truth_not_met_is_shown_separately(self):
        with tempfile.TemporaryDirectory() as root:
            f = make_run(root, 'docked', state='review', reason='docked with part',
                         events=['Initializing', 'guarded approach', 'close', 'check grip', 'lift', 'withdraw', 'hold for visual check', 'Carry posture', 'Carry walk'],
                         carry=docked_carry(ok=False), audit=True)
            p = tv.phases(f)
        rows = {r['key']: r for r in p['phases']}
        self.assertEqual(rows['pick']['status'], 'reached')
        self.assertEqual(rows['dock']['status'], 'reached')
        self.assertIn('engine truth', rows['dock']['evaluation'])
        self.assertIn('no', rows['dock']['evaluation'])
        self.assertFalse(p['dock_truth'])
        self.assertEqual(rows['place']['status'], 'not reached')
        self.assertEqual(rows['place']['detail'], 'No placement record in this run.')
        self.assertIn('No engine truth for placement', rows['place']['evaluation'])
        self.assertEqual(rows['release']['status'], 'not reached')
        self.assertEqual(p['reason'], 'docked with part')
        self.assertEqual(p['last_reached'], 'Dock (controller claim)')

    def test_carry_failure_reason_and_phases_not_reached(self):
        with tempfile.TemporaryDirectory() as root:
            f = make_run(root, 'failed', state='review', reason='carry failed: vis_back: move timeout',
                         events=['Initializing', 'guarded approach', 'close', 'lift', 'withdraw', 'Carry posture', 'Carry walk'],
                         carry=dict(policy_events=[], fall=False, lost_part=False, clean_carry=True, drift_within_dev_gate=True, drift_max_mm=4.0))
            p = tv.phases(f)
        rows = {r['key']: r for r in p['phases']}
        self.assertEqual(rows['dock']['status'], 'not reached')
        self.assertEqual(rows['dock']['detail'], 'Controller did not claim a dock.')
        self.assertEqual(rows['hold']['status'], 'not reached')
        self.assertEqual(p['reason'], 'carry failed: vis_back: move timeout')
        self.assertEqual(p['kind'], 'run ended')
        self.assertEqual(p['last_reached'], 'Carry walk')

    def test_placement_not_placed_shows_logged_reason(self):
        with tempfile.TemporaryDirectory() as root:
            carry = docked_carry(ok=True)
            carry['carry_end']['place'] = dict(status=dict(status='not placed', reason='in-hand estimate rejected (None)'), segments=None)
            f = make_run(root, 'np', state='review', reason='place not placed: in-hand estimate rejected (None)', events=['lift', 'withdraw', 'Carry walk'], carry=carry)
            p = tv.phases(f)
        place = {r['key']: r for r in p['phases']}['place']
        self.assertEqual(place['status'], 'not reached')
        self.assertEqual(place['detail'], 'Controller: not placed: in-hand estimate rejected (None)')
        self.assertFalse(p['placed'])

    def test_placement_segments_and_release(self):
        with tempfile.TemporaryDirectory() as root:
            carry = docked_carry(ok=True)
            carry['carry_end']['place'] = dict(status=None, segments=['insert', 'lower', 'release', 'settle'])
            f = make_run(root, 'placed', state='review', reason='place done', events=['lift', 'Carry walk'], carry=carry)
            p = tv.phases(f)
        rows = {r['key']: r for r in p['phases']}
        self.assertEqual(rows['place']['status'], 'reached')
        self.assertEqual(rows['place']['detail'], 'Controller placement segments ran: insert, lower, release, settle')
        self.assertEqual(rows['release']['status'], 'reached')
        self.assertTrue(p['placed'] and p['released'])

    def test_running_and_error_runs_are_not_outcomes(self):
        with tempfile.TemporaryDirectory() as root:
            running = make_run(root, 'run', state='running', reason='', events=['Initializing'], audit=False)
            err = make_run(root, 'err', state='error', reason="'collision'", events=['Initializing'], audit=False)
            pr, pe = tv.phases(running), tv.phases(err)
        self.assertTrue(pr['kind'].startswith('no final result'))
        self.assertTrue(pe['kind'].startswith('run error'))
        self.assertEqual(pe['reason'], "'collision'")

    def test_summary_counts_read_from_files(self):
        with tempfile.TemporaryDirectory() as root:
            a = make_run(root, 'a', slot='S13', state='review', reason='docked with part', events=['Carry walk'], carry=docked_carry(ok=True))
            b = make_run(root, 'b', slot='S15', state='review', reason='carry failed: fall (sensor tilt)', events=['Carry walk'],
                         carry=dict(docked_carry(ok=False), policy_events=[]))
            c = make_run(root, 'c', slot='S15', state='running', events=['Initializing'], audit=False)
            d = make_run(root, 'd', transfer=False, state='review', reason='pick', events=['lift'])
            bad = Path(root) / 'bad'
            bad.mkdir()
            (bad / 'config.json').write_text('{"transfer": "D01"}')
            (bad / 'state.json').write_text('not json')
            s = tv.summary([a, b, c, d, bad])
        self.assertEqual((s['runs'], s['ended'], s['no_result'], s['unreadable']), (3, 2, 1, 1))
        self.assertEqual((s['dock_claim'], s['dock_truth']), (1, 1))
        self.assertEqual(s['slots'], {'S13': 1, 'S15': 2})
        text = tv.summary_text(s)
        self.assertIn('3 runs (2 ended', text)
        self.assertIn('All D01 dev transfer runs, mixed code/configs', text)
        self.assertIn("Controller dock claim (stop reason 'docked with part' or 'Destination dock ready' event): 1 runs", text)
        self.assertIn('audit.carry.corridor_dev_ok holds on 1 runs', text)
        self.assertIn('not confirmed by evaluation truth unless the base is within 2 cm and 2 deg', text)
        self.assertIn('station-mode subset is not identifiable', text)

    def test_truth_at_stop_counts_even_when_stop_reason_is_not_dock(self):
        with tempfile.TemporaryDirectory() as root:
            carry = dict(docked_carry(ok=True), carry_end=dict(events=[], place=dict(status=None, segments=['insert', 'release'])))
            carry['corridor_dev_ok'] = False
            carry['policy_events'] = []
            f = make_run(root, 'placing', state='review', reason='place done', events=['lift', 'Carry walk'], carry=carry)
            p = tv.phases(f)
        self.assertTrue(p['dock_truth'])
        self.assertFalse(p['corridor_ok'])
        rows = {r['key']: r for r in p['phases']}
        self.assertIn('within 2 cm and 2 deg: yes', rows['dock']['evaluation'])
        self.assertIn('checked only when stop reason is docked with part', rows['dock']['evaluation'])
        self.assertEqual(rows['release']['label'], 'Release (controller)')

    def test_characterisation_runs_are_excluded_and_malformed_folders_counted(self):
        with tempfile.TemporaryDirectory() as root:
            ch = make_run(root, 'ch', state='review', reason='char segment complete', events=['Carry walk'], carry=docked_carry(ok=True))
            cfg = json.loads((ch / 'config.json').read_text()); cfg['char'] = 'x'; (ch / 'config.json').write_text(json.dumps(cfg))
            bad = Path(root) / 'bad'; bad.mkdir(); (bad / 'config.json').write_text('{"transfer": "D01"}')
            (bad / 'state.json').write_text('[1, 2]'); (bad / 'audit.json').write_text('[]')
            s = tv.summary([ch, bad])
        self.assertEqual((s['runs'], s['characterisation'], s['unreadable']), (0, 1, 1))

    def test_banner_states_gate_status(self):
        self.assertIn('development; gates pending', tv.BANNER.lower())


class StationTransferTest(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.tmp = Path(self._dir.name)
        self.store = self.tmp / 'store'
        self.store.mkdir()
        self.extra = self.tmp / 'dev'
        self.extra.mkdir()
        self.cal_path = self.tmp / 'calibration.json'
        self.cal_path.write_text(json.dumps({k: CAL_FIELDS[k] for k in POLICY_KEYS}))
        self.patches = [mock.patch.object(station, 'STORE', self.store), mock.patch.object(station, 'EXTRA', [self.extra]),
                        mock.patch.object(station, 'ACTIVE', None), mock.patch.object(station, 'PORT', 8799, create=True),
                        mock.patch.dict(os.environ, {'TRIM_TRANSFER_CALIBRATION': str(self.cal_path)}),
                        mock.patch.object(station, 'DEV_CACHE', dict(t=-1e9, items=[])),
                        mock.patch.object(station, 'SUMMARY_CACHE', dict(t=-1e9, value=None))]
        for p in self.patches:
            p.start()
        self.thread = mock.patch.object(station.threading, 'Thread')
        self.Thread = self.thread.start()

    def tearDown(self):
        self.thread.stop()
        for p in reversed(self.patches):
            p.stop()
        self._dir.cleanup()

    def test_start_transfer_config_env_and_calibration(self):
        out = station.action(dict(action='start', mode='transfer', slot='S13', seed=9201, backend='native', camera='overview'))
        self.assertTrue(out['active'])
        f = self.store / out['active']
        cfg = json.loads((f / 'config.json').read_text())
        self.assertEqual((cfg['slot'], cfg['seed'], cfg['transfer'], cfg['inhand_dock'], cfg['solver'], cfg['walk']), ('S13', 9201, 'D01', True, 'stick', False))
        self.assertEqual(cfg['mode'], 'transfer')
        self.assertTrue((f / 'inhand_calibration.json').is_file())
        kw = self.Thread.call_args.kwargs
        folder, env, cwd = kw['args'][0], kw['args'][2], kw['args'][3]
        self.assertEqual(folder, f)
        self.assertEqual(env['TRIM_TRANSFER_PLACE'], '1')
        self.assertEqual(env['TRIM_CARRY_QPLAN'], '1')
        self.assertEqual(env['TRIM_DEST_LOG'], str(f / 'dest_log.json'))
        self.assertFalse([k for k in env if k.startswith('NAV')])
        self.assertEqual(cwd, str(station.TRANSFER_DIR))
        with self.assertRaises(ValueError):
            station.action(dict(action='start', mode='transfer', slot='S14', seed=1))
        self.assertEqual(station.ACTIVE, out['active'])

    def test_start_transfer_refusals(self):
        cases = [dict(slot='S01'), dict(slot='S25'), dict(slot='S13', walk=True), dict(slot='S13', backend='warp'),
                 dict(slot='S13', seed=10000000), dict(slot='S13', camera='nope')]
        for extra in cases:
            data = {**dict(action='start', mode='transfer', seed=0, backend='native'), **extra}
            with self.assertRaises(ValueError, msg=str(extra)):
                station.action(data)
        self.assertFalse(list(self.store.iterdir()))

    def test_refuses_without_calibration(self):
        with mock.patch.dict(os.environ, {'TRIM_TRANSFER_CALIBRATION': ''}):
            info = station.transfer_info()
            self.assertFalse(info['available'])
            with self.assertRaisesRegex(ValueError, 'not configured'):
                station.action(dict(action='start', mode='transfer', slot='S13', seed=0))
        self.cal_path.write_text(json.dumps({'schema': 'wrong'}))
        self.assertFalse(station.transfer_info()['available'])

    def test_pick_start_unchanged(self):
        station.action(dict(action='start', slot='S13', seed=0, backend='native', camera='overview', walk=False))
        kw = self.Thread.call_args.kwargs
        self.assertEqual(len(kw['args']), 2)
        self.assertNotIn('env', kw)

    def test_extra_store_is_read_only_and_tagged(self):
        make_run(self.extra, 'dev-run', slot='S15', state='review', reason='carry failed: vis_back: move timeout', events=['Carry walk'],
                 carry=docked_carry(ok=False))
        make_run(self.store, 'station-run', slot='S13', state='review', reason='pick trial', events=['lift'], transfer=False)
        before = sorted(str(p) for p in self.extra.rglob('*'))
        station.index()
        self.assertEqual(station.CATALOG[0]['id'], 'station-run')          # landing default stays a station run
        dev = [r for r in station.CATALOG if r['id'] == 'dev-run'][0]
        self.assertEqual((dev['store'], dev['mode']), ('development', 'transfer'))
        folder, store = station.locate('dev-run')
        self.assertEqual((folder, store), (self.extra / 'dev-run', 'development'))
        self.assertEqual(sorted(str(p) for p in self.extra.rglob('*')), before)   # nothing written into the dev store
        self.assertEqual(station.locate('missing-run'), (None, None))
        with self.assertRaises(ValueError):
            station.locate('../escape')

    def test_station_run_wins_over_same_id_in_extra(self):
        make_run(self.extra, 'same', slot='S13', state='review', reason='dev', events=[], transfer=True)
        make_run(self.store, 'same', slot='S13', state='review', reason='station', events=[], transfer=False)
        self.assertEqual(station.locate('same')[1], 'station')
        station.index()
        self.assertEqual(len([r for r in station.CATALOG if r['id'] == 'same']), 1)

    def test_corrupt_run_does_not_break_catalog(self):
        bad = self.store / 'cell-bad'
        bad.mkdir()
        (bad / 'state.json').write_text('{"state": ')
        (bad / 'config.json').write_text('{}')
        make_run(self.extra, 'dev-ok', state='review', reason='x', events=[], carry={})
        broken = self.extra / 'dev-broken'
        broken.mkdir()
        (broken / 'config.json').write_text('{"transfer": "D01"}')
        (broken / 'state.json').write_text('[')
        station.index()
        self.assertEqual([r['id'] for r in station.CATALOG if r['store'] == 'development'], ['dev-ok'])

    def test_transfer_info_reports_slots_and_summary(self):
        make_run(self.extra, 'dev-a', slot='S13', state='review', reason='docked with part', events=['Carry walk'], carry=docked_carry(ok=True))
        info = station.transfer_info()
        self.assertTrue(info['available'])
        self.assertEqual(info['slots'][0], 'S13')
        self.assertEqual(info['slots'][-1], 'S24')
        self.assertEqual(info['summary']['runs'], 1)
        self.assertIn('development; gates pending', info['banner'].lower())

    def _shelf_run(self, name, start, when=None):
        f = make_run(self.extra, name, slot='S07', state='review', reason='Check extraction', events=['lift'], transfer=False)
        cfg = json.loads((f / 'config.json').read_text())
        cfg.update(shelf_regrasp=True, depth=True, stock=True, profile='standard')
        (f / 'config.json').write_text(json.dumps(cfg))
        s_ = json.loads((f / 'state.json').read_text())
        s_.update(start=start, order=dict(source='S07', destination='D01', part='part2'))
        (f / 'state.json').write_text(json.dumps(s_))
        if when is not None:
            os.utime(f / 'state.json', (when, when))
        return f

    def test_development_lists_every_mode_newest_first(self):
        make_run(self.extra, 'dev-tr', slot='S13', state='review', reason='x', events=[], transfer=True)
        make_run(self.extra, 'dev-pick', slot='S01', state='review', reason='pick', events=[], transfer=False)
        self._shelf_run('shelf-s07-ebb-1', '2026-12-21T03:00:00.000+00:00')
        self._shelf_run('shelf-s07-ebb-2', '2026-12-21T04:00:00.000+00:00')
        (self.extra / 'shelf-no-state').mkdir()
        (self.extra / 'shelf-no-state' / 'config.json').write_text(json.dumps(dict(shelf_regrasp=True)))
        before = sorted(str(p) for p in self.extra.rglob('*'))
        station.index()
        dev = [r for r in station.CATALOG if r['store'] == 'development']
        self.assertEqual([r['id'] for r in dev], ['shelf-s07-ebb-2', 'shelf-s07-ebb-1', 'dev-pick', 'dev-tr'])
        self.assertEqual({r['id']: r['mode'] for r in dev},
                         {'shelf-s07-ebb-2': 'shelf_regrasp', 'shelf-s07-ebb-1': 'shelf_regrasp', 'dev-pick': 'pickup', 'dev-tr': 'transfer'})
        self.assertEqual(station.locate('shelf-s07-ebb-2'), (self.extra / 'shelf-s07-ebb-2', 'development'))
        self.assertEqual(station.locate('shelf-no-state'), (None, None))
        self.assertEqual(sorted(str(p) for p in self.extra.rglob('*')), before)

    def test_per_mode_limit_keeps_other_modes_listed(self):
        for i in range(4):
            make_run(self.extra, 'tr-%d' % i, slot='S13', state='review', reason='x', events=[], transfer=True)
            os.utime(self.extra / ('tr-%d' % i) / 'state.json', (1000 + i, 1000 + i))
        for i in range(2):
            self._shelf_run('sh-%d' % i, '2026-12-21T0%d:00:00.000+00:00' % (i + 1), when=500 + i)
        with mock.patch.object(station, 'DEV_LIMIT', 2):
            station.index()
        ids = {r['id'] for r in station.CATALOG if r['store'] == 'development'}
        # Two newest transfers by state-file time, and both shelf runs (their own limit).
        self.assertEqual(ids, {'tr-2', 'tr-3', 'sh-0', 'sh-1'})

    def test_non_transfer_dev_run_is_loadable_and_tagged(self):
        self._shelf_run('shelf-s07-ebb-9', '2026-12-21T05:00:00.000+00:00')
        station.index()
        self.assertEqual(station.locate('shelf-s07-ebb-9')[1], 'development')
        cfg = json.loads((self.extra / 'shelf-s07-ebb-9' / 'config.json').read_text())
        self.assertEqual(station.run_mode(cfg), 'shelf_regrasp')
        self.assertEqual(station.run_mode({}), 'pickup')
        self.assertEqual(station.run_mode(dict(transfer='D01')), 'transfer')

    def test_web_labels_development_non_transfer_runs(self):
        js = (Path(station.WEB) / 'app.js').read_text()
        self.assertIn("'development; gate pending'", js)
        self.assertIn("'Shelf regrasp'", js)
        self.assertIn('stillFallback', js)
        self.assertIn('Development store, gate pending', js)

    def test_web_files_expose_transfer_mode(self):
        web = Path(station.WEB)
        html = (web / 'index.html').read_text()
        js = (web / 'app.js').read_text()
        self.assertIn('value="transfer"', html)
        self.assertIn('id="phases"', html)
        self.assertIn("cfg.mode==='transfer'", js)
        self.assertIn('Evaluation (engine truth)', js)
        self.assertNotIn('Loaded transfer not enabled', html)


if __name__ == '__main__':
    unittest.main()
