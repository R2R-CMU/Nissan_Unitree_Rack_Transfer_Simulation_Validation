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


MISSING = object()


MISSING_FAULTS = object()


def loss_run(root, name, *, state='review', lost=True, ff=58550, sim=81.821, ticks=63815, segments=None, raw=None, faults=None):
    """Planted transfer run with an audit carry record. raw replaces audit.json text (broken JSON case)."""
    carry = dict(stop='carry failed: Destination approach: Dock window not reached after retries', ticks=ticks, fall=False,
                 faults=faults or dict(part_rack=0, part_floor=0 if lost is False else 211912, robot_rack=0, robot_part_other=0, left_arm=0),
                 policy_events=[], carry_end=dict(events=[], place=dict(status=None, segments=segments)))
    if lost is not MISSING:
        carry['lost_part'] = lost
    if ff is not MISSING:
        carry['first_fault_tick'] = ff
    if faults is MISSING_FAULTS:
        del carry['faults']
    f = make_run(root, name, state=state, reason=carry['stop'])
    (f / 'audit.json').write_text(raw if raw is not None else json.dumps(dict(passed_transfer=False, sim_seconds=sim, carry=carry)))
    return f


class PartLossTest(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.root = Path(self._dir.name)

    def tearDown(self):
        self._dir.cleanup()

    def loss(self, f, state='review'):
        return tv.part_loss(f, dict(state=state))

    def test_planted_lost_run_gives_time_from_first_fault_tick(self):
        # Run clock: sim_seconds 81.821 minus the 63815 ms carry window gives a carry start at 18.006 s;
        # 58550 ms lies inside the window, so the time is 58.55 s.
        f = loss_run(self.root, 'lost-a')
        out = self.loss(f)
        self.assertEqual((out['lost_part'], out['lost_at_s']), (True, 58.55))
        self.assertEqual(out['label'], 'Part lost, on the floor at 58.55 s')

    def test_second_lost_run_uses_its_own_tick(self):
        f = loss_run(self.root, 'lost-b', ff=57212, sim=81.621, ticks=63635)
        self.assertEqual(self.loss(f)['lost_at_s'], 57.21)

    def test_kept_run_is_not_lost(self):
        f = loss_run(self.root, 'kept', lost=False, ff=None)
        out = self.loss(f)
        self.assertEqual((out['lost_part'], out['lost_at_s']), (False, None))
        self.assertNotIn('lost', out['label'].lower())

    def test_missing_field_is_unknown_and_never_guessed(self):
        f = loss_run(self.root, 'no-field', lost=MISSING)
        out = self.loss(f)
        self.assertEqual((out['lost_part'], out['lost_at_s']), ('unknown', None))
        self.assertEqual(out['label'], 'Part loss not recorded')

    def test_non_boolean_flag_is_unknown(self):
        for i, value in enumerate(('yes', 1, None)):
            f = loss_run(self.root, 'flag-%d' % i, lost=value)
            self.assertEqual(self.loss(f)['lost_part'], 'unknown')

    def test_broken_audit_json_is_unknown(self):
        f = loss_run(self.root, 'broken', raw='{"carry": {"lost_part": tru')
        out = self.loss(f)
        self.assertEqual((out['lost_part'], out['lost_at_s']), ('unknown', None))
        self.assertIn('not valid JSON', out['note'])

    def test_missing_audit_and_non_transfer_run_are_unknown(self):
        f = make_run(self.root, 'no-audit', audit=False)
        self.assertEqual(self.loss(f)['lost_part'], 'unknown')
        g = make_run(self.root, 'pickup', transfer=False, carry=None)
        self.assertEqual(self.loss(g)['lost_part'], 'unknown')

    def test_active_run_is_unknown_even_with_a_flag(self):
        f = loss_run(self.root, 'active')
        self.assertEqual(self.loss(f, state='running')['lost_part'], 'unknown')

    def test_fault_tick_outside_the_window_keeps_the_flag_without_time(self):
        # Carry window starts at 81821 - 63815 = 18006 ms; a fault at 5000 ms belongs to the pick. The flag itself is
        # measured in the carry window only, so it is never hidden.
        f = loss_run(self.root, 'early', ff=5000)
        out = self.loss(f)
        self.assertEqual((out['lost_part'], out['lost_at_s']), (True, None))
        for sim in (0, -1, 1e308, 10**400):
            out = self.loss(loss_run(self.root, 'clock-%d' % len(str(sim)) + ('n' if sim < 0 else ''), sim=sim))
            self.assertEqual((out['lost_part'], out['lost_at_s']), (True, None), sim)

    def test_contact_before_the_drop_gives_no_time(self):
        # first_fault_tick is the first contact of any kind; a rack contact means it is not the loss time.
        f = loss_run(self.root, 'rack-first', faults=dict(part_rack=3, part_floor=9, robot_rack=0, robot_part_other=0, left_arm=0))
        out = self.loss(f)
        self.assertEqual((out['lost_part'], out['lost_at_s']), (True, None))
        self.assertEqual(out['label'], 'Part lost (time not recorded)')

    def test_window_that_cannot_be_checked_gives_no_time(self):
        f = loss_run(self.root, 'no-window', sim=None)
        self.assertEqual((self.loss(f)['lost_part'], self.loss(f)['lost_at_s']), (True, None))
        g = loss_run(self.root, 'neg-tick', ff=-5, ticks=63815, sim=63.8)
        self.assertEqual(self.loss(g)['lost_at_s'], None)

    def test_loss_without_a_fault_tick_keeps_the_flag_without_time(self):
        f = loss_run(self.root, 'no-tick', ff=MISSING)
        self.assertEqual((self.loss(f)['lost_part'], self.loss(f)['lost_at_s']), (True, None))
        self.assertEqual(self.loss(f)['label'], 'Part lost (time not recorded)')

    def test_flag_in_a_release_run_is_shown_and_not_decided(self):
        f = loss_run(self.root, 'placed', segments=['approach', 'release'])
        out = self.loss(f)
        self.assertEqual(out['lost_part'], 'unknown')
        self.assertEqual(out['label'], 'Loss flagged; controller also released the part')

    def test_cache_follows_the_audit_file(self):
        f = loss_run(self.root, 'changing', lost=False, ff=None)
        self.assertEqual(self.loss(f)['lost_part'], False)
        (f / 'audit.json').write_text(json.dumps(dict(sim_seconds=81.821, carry=dict(lost_part=True, first_fault_tick=58550, ticks=63815))))
        self.assertEqual(self.loss(f)['lost_part'], True)

    def test_catalog_row_carries_the_fields_and_stays_json_safe(self):
        lost = loss_run(self.root, 'row-lost')
        kept = loss_run(self.root, 'row-kept', lost=False, ff=None)
        row = station.row(lost, 'development')
        self.assertEqual((row['lost_part'], row['lost_at_s'], row['reason'][:12]), (True, 58.55, 'carry failed'))
        self.assertEqual(station.row(kept, 'development')['lost_part'], False)
        json.dumps(station.row(kept, 'development'), allow_nan=False)

    def test_flag_false_is_not_kept_when_nothing_was_measured(self):
        f = loss_run(self.root, 'nocarry', lost=False, ff=None)
        a = json.loads((f / 'audit.json').read_text()); a['carry']['ticks'] = 0
        (f / 'audit.json').write_text(json.dumps(a))
        out = tv.part_loss(f)
        self.assertEqual((out['lost_part'], out['label']), ('unknown', 'Carry did not start'))

    def test_flag_false_with_floor_contact_is_unknown(self):
        f = loss_run(self.root, 'floor', lost=False, ff=None)
        a = json.loads((f / 'audit.json').read_text()); a['carry']['faults'] = {'part_floor': 12, 'part_rack': 0}
        (f / 'audit.json').write_text(json.dumps(a))
        out = tv.part_loss(f)
        self.assertEqual((out['lost_part'], out['label']), ('unknown', 'Part touched the floor, loss not flagged'))

    def test_read_error_is_not_cached(self):
        f = loss_run(self.root, 'flaky', lost=False, ff=None)
        with mock.patch.object(Path, 'read_text', side_effect=OSError('busy')):
            self.assertEqual(tv.part_loss(f)['lost_part'], 'unknown')
        self.assertIs(tv.part_loss(f)['lost_part'], False)

    def test_web_shows_the_label_and_search_matches_lost(self):
        js = (Path(station.WEB) / 'app.js').read_text()
        html = (Path(station.WEB) / 'index.html').read_text()
        self.assertIn('x.lost_label', js)
        self.assertIn("put('loss',loss.label", js)
        self.assertIn('id="loss"', html)


SEARCH_CHECK_JS = r"""
const fs=require('fs');
const src=fs.readFileSync(process.argv[2],'utf8');
const body=src.slice(src.indexOf('// SEARCH-BEGIN'),src.indexOf('// SEARCH-END'));
const runMatches=new Function(body+';return runMatches;')();
const rows=JSON.parse(fs.readFileSync(process.argv[3],'utf8'));
const out={};
for(const q of ['lost','part lost','']) out[q]=rows.filter(x=>runMatches(x,x.slot+' / t',q)).map(x=>x.id);
console.log(JSON.stringify(out));
"""


class LossRulesTest(unittest.TestCase):
    """Rules for false / unknown / malformed fields, the run-not-finished state, the carry-walk wording and the replay lookup."""
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.root = Path(self._dir.name)

    def tearDown(self):
        self._dir.cleanup()

    def test_false_needs_measured_ticks_and_no_floor_contact(self):
        ok = loss_run(self.root, 'false-ok', lost=False, ff=None, faults=dict(part_rack=0, part_floor=0))
        self.assertEqual(tv.part_loss(ok, dict(state='review'))['label'], 'No part loss recorded')
        bad_floor = loss_run(self.root, 'false-floor', lost=False, ff=None, faults=dict(part_rack=0, part_floor=4))
        self.assertEqual(tv.part_loss(bad_floor, dict(state='review'))['lost_part'], 'unknown')
        no_faults = loss_run(self.root, 'false-nofaults', lost=False, ff=None, faults=MISSING_FAULTS)
        self.assertEqual(tv.part_loss(no_faults, dict(state='review'))['lost_part'], 'unknown')
        str_ticks = loss_run(self.root, 'false-ticks', lost=False, ff=None, ticks='63815')
        self.assertEqual(tv.part_loss(str_ticks, dict(state='review'))['lost_part'], 'unknown')

    def test_true_with_malformed_neighbours_has_no_time(self):
        for name, kw in [('faults-bad', dict(faults='oops')), ('ticks-bad', dict(ticks='x')), ('ff-float', dict(ff=58.5)),
                         ('ff-bool', dict(ff=True)), ('sim-bad', dict(sim='81'))]:
            f = loss_run(self.root, name, **kw)
            out = tv.part_loss(f, dict(state='review'))
            self.assertEqual((out['lost_part'], out['lost_at_s']), (True, None), name)

    def test_zero_ticks_and_not_finished_notes(self):
        f = loss_run(self.root, 'zero', lost=False, ff=None, ticks=0)
        self.assertEqual(tv.part_loss(f, dict(state='review'))['label'], 'Carry did not start')
        g = loss_run(self.root, 'active2')
        out = tv.part_loss(g, dict(state='running'))
        self.assertEqual((out['lost_part'], out['note']), ('unknown', 'run not finished'))

    def test_carry_walk_line_comes_from_the_loss_record(self):
        measured = loss_run(self.root, 'walk-lost')
        ev = tv.phases(measured)['phases']
        walk = [r for r in ev if r['key'] == 'carry'][0]['evaluation']
        self.assertIn('part lost', walk.lower())
        self.assertNotIn('part lost no', walk.lower())
        unknown = loss_run(self.root, 'walk-unknown', lost=MISSING)
        walk_u = [r for r in tv.phases(unknown)['phases'] if r['key'] == 'carry'][0]['evaluation']
        self.assertNotIn('part lost no', walk_u.lower())
        self.assertIn('part loss not recorded', walk_u.lower())
        zero = loss_run(self.root, 'walk-zero', lost=False, ff=None, ticks=0)
        walk_z = [r for r in tv.phases(zero)['phases'] if r['key'] == 'carry'][0]['evaluation']
        self.assertIn('not measured', walk_z)

    def test_replay_store_is_used_only_without_a_run_recording(self):
        from . import replay_offline as ro
        run = self.root / 'run-x'
        run.mkdir()
        replay = self.root / 'replays'
        (replay / 'run-x' / 'movies').mkdir(parents=True)
        (replay / 'run-x' / 'movies.json').write_text(json.dumps(dict(views={'overview': 'x'}, label=ro.LABEL, source_folder=str(run.resolve()))))
        with mock.patch.object(station, 'REPLAY_ROOT', replay):
            self.assertEqual(station.replay_folder('run-x', run), replay / 'run-x')
            own = self.root / 'own'
            own.mkdir()
            (own / 'movies.json').write_text('{}')
            self.assertEqual(station.replay_folder('run-x', own), own)

    def test_render_skips_finished_replays_and_writes_nothing_into_the_run(self):
        from . import replay_offline as ro
        store = self.root / 'dev-y'
        store.mkdir()
        run = store / 'run-y'
        run.mkdir()
        (run / 'state.json').write_text(json.dumps(dict(state='review')))
        (run / 'trajectory.npz').write_bytes(b'')
        replay = self.root / 'rep'
        (replay / 'run-y').mkdir(parents=True)
        (replay / 'run-y' / 'movies.json').write_text(json.dumps(dict(views={}, label=ro.LABEL, source_folder=str(run.resolve()))))
        before = sorted(p.name for p in run.iterdir())
        with mock.patch.object(ro, 'REPLAY_ROOT', replay):
            self.assertTrue(ro.done(run))
            ro.main(['--store', str(store), '--run', 'run-y'])
        self.assertEqual(sorted(p.name for p in run.iterdir()), before)

    def test_replay_for_another_copy_of_the_run_is_not_used(self):
        from . import replay_offline as ro
        run = self.root / 'copy-a'
        run.mkdir()
        other = self.root / 'copy-b'
        other.mkdir()
        replay = self.root / 'rep2'
        (replay / 'copy-a').mkdir(parents=True)
        (replay / 'copy-a' / 'movies.json').write_text(json.dumps(dict(views={'overview': 'x'}, label=ro.LABEL, source_folder=str(other.resolve()))))
        with mock.patch.object(station, 'REPLAY_ROOT', replay):
            self.assertEqual(station.replay_folder('copy-a', run), run)

    def test_replay_root_must_not_be_or_overlap_a_run_store(self):
        from . import replay_offline as ro
        store = self.root / 'store'
        store.mkdir()
        run = store / 'r1'
        run.mkdir()
        for root in (store, store / 'inside', self.root):
            with self.assertRaises(ValueError):
                ro.check_root(root, [store])
        ro.check_root(self.root / 'elsewhere', [store])

    def test_render_refuses_a_replay_target_that_is_the_run(self):
        from . import replay_offline as ro
        run = self.root / 'store2' / 'r2'
        run.mkdir(parents=True)
        (run / 'movies.json').write_text('{}')
        with self.assertRaises(ValueError):
            ro.render_run(run, root=self.root / 'store2')   # root inside the run store: refused before any work

    def test_malformed_floor_and_ticks_keep_true_without_time(self):
        for name, kw in [('floor-null', dict(faults=dict(part_rack=0, part_floor=None))), ('floor-str', dict(faults=dict(part_rack=0, part_floor='9'))),
                         ('ticks-zero', dict(ticks=0)), ('floor-neg', dict(faults=dict(part_rack=0, part_floor=-1)))]:
            f = loss_run(self.root, name, **kw)
            out = tv.part_loss(f, dict(state='review'))
            self.assertEqual((out['lost_part'], out['lost_at_s']), (True, None), name)
        f = loss_run(self.root, 'segments-str', segments='release')
        self.assertEqual(tv.part_loss(f, dict(state='review'))['lost_part'], True)

    def test_false_with_negative_floor_is_unknown(self):
        f = loss_run(self.root, 'false-neg', lost=False, ff=None, faults=dict(part_rack=0, part_floor=-1))
        self.assertEqual(tv.part_loss(f, dict(state='review'))['lost_part'], 'unknown')

    def test_store_not_passed_on_the_command_line_is_still_protected(self):
        from . import replay_offline as ro
        other = self.root / 'other-store'
        other.mkdir()
        with mock.patch.dict(os.environ, {'TRIM_EXTRA_RUNS': str(other)}):
            with self.assertRaises(ValueError):
                ro.check_root(other / 'replays', ro.known_stores([]))

    def test_render_will_not_replace_a_run_folder_or_foreign_directory(self):
        from . import replay_offline as ro
        run = self.tiny_run('store3', 'r3')
        foreign = self.root / 'rep3' / 'r3'
        foreign.mkdir(parents=True)
        (foreign / 'notes.txt').write_text('mine')
        self.assertFalse(ro._is_our_partial(foreign))
        with self.assertRaises(ValueError):
            self.tiny_render(run, self.root / 'rep3')
        self.assertEqual((foreign / 'notes.txt').read_text(), 'mine')
        with self.assertRaises(ValueError):
            ro.check_root(self.root / 'store3', [])       # a store nobody listed is recognised by its content

    def tiny_run(self, store, name):
        import numpy as np
        run = self.root / store / name
        run.mkdir(parents=True)
        (run / 'state.json').write_text('{"state": "review"}')
        (run / 'scene.xml').write_text('<mujoco><worldbody><body><freejoint/><geom size=".1"/></body></worldbody></mujoco>')
        np.savez(run / 'trajectory.npz', qpos=np.tile([0., 0, 1, 1, 0, 0, 0], (5, 1)), time=np.arange(5) / 25, fps=25)
        return run

    def tiny_render(self, run, root, view=None, env=None):
        import mujoco as mj
        import numpy as np
        from . import engine, replay, replay_offline as ro
        root.mkdir(exist_ok=True)
        frame = view or (lambda r, m, d, name: np.zeros((r.height, r.width, 3), np.uint8))
        with mock.patch.object(engine, 'model', mj.MjModel.from_xml_string), mock.patch.object(replay, 'view', frame), \
                mock.patch.dict(os.environ, env or {}):
            return ro.render_run(run, root=root, width=128)

    def test_real_render_failing_encoder_and_folder_appearing_midway(self):
        import shutil
        import numpy as np
        from . import replay_offline as ro
        if shutil.which('ffmpeg') is None:
            self.skipTest('ffmpeg not installed')
        run = self.tiny_run('store4', 'r4')
        before = {p.name: p.read_bytes() for p in run.iterdir()}
        root = self.root / 'rep4'
        out = self.tiny_render(run, root)
        self.assertEqual((out['frames'], out['label']), (5, ro.LABEL))
        self.assertTrue(ro.done(run, root))
        later = (root / 'r4' / 'movies.json').stat().st_mtime + 5
        os.utime(run / 'trajectory.npz', (later, later))          # recorded again after the replay
        self.assertFalse(ro.done(run, root))
        with self.assertRaises(ValueError):
            self.tiny_render(run, root)                           # stale replay: refused, not deleted
        self.assertTrue((root / 'r4' / 'movies.json').is_file())
        # an encoder that writes a good file but exits 1 must not pass
        binaries = self.root / 'bin'
        binaries.mkdir()
        fake = binaries / 'ffmpeg'
        fake.write_text('#!/bin/sh\n%s "$@"\nexit 1\n' % shutil.which('ffmpeg'))
        fake.chmod(0o755)
        run5 = self.tiny_run('store4', 'r5')
        with self.assertRaisesRegex(ValueError, 'Encoding failed'):
            self.tiny_render(run5, self.root / 'rep5', env={'PATH': str(binaries) + os.pathsep + os.environ['PATH']})
        self.assertEqual(list((self.root / 'rep5').iterdir()), [])
        # evidence that appears at the target while rendering is kept
        target = self.root / 'rep6' / 'r5'

        def view(r, m, d, name):
            target.mkdir(exist_ok=True)
            (target / 'state.json').write_text('evidence')
            return np.zeros((r.height, r.width, 3), np.uint8)
        with self.assertRaises(ValueError):
            self.tiny_render(run5, self.root / 'rep6', view=view)
        self.assertEqual((target / 'state.json').read_text(), 'evidence')
        self.assertFalse((self.root / 'rep6' / 'r5.partial').exists())
        self.assertEqual({p.name: p.read_bytes() for p in run.iterdir()}, before)

    def test_replay_without_label_is_not_served(self):
        run = self.root / 'nolabel'
        run.mkdir()
        rep = self.root / 'rep7' / 'nolabel'
        rep.mkdir(parents=True)
        (rep / 'movies.json').write_text(json.dumps(dict(views={'overview': 'x'}, source_folder=str(run.resolve()))))
        with mock.patch.object(station, 'REPLAY_ROOT', self.root / 'rep7'):
            self.assertEqual(station.replay_folder('nolabel', run), run)

    def test_malformed_placement_record_keeps_true_without_time(self):
        for bad in (5, 'release'):
            f = loss_run(self.root, 'seg-%s' % bad, segments=bad)
            out = tv.part_loss(f, dict(state='review'))
            self.assertEqual((out['lost_part'], out['lost_at_s']), (True, None), bad)

    def test_search_matcher_in_node(self):
        import shutil, subprocess
        if shutil.which('node') is None:
            self.skipTest('node not installed')
        rows = [dict(id='a', slot='S7', mode='transfer', reason='carry failed: Rack lost', lost_part=False, lost_label='No part loss recorded', backend='native'),
                dict(id='b', slot='S7', mode='transfer', reason='carry failed: fall', lost_part=True, lost_label='Part lost, on the floor at 58.55 s', backend='native'),
                dict(id='c', slot='S7', mode='pickup', reason='', lost_part='unknown', backend='native')]
        data = self.root / 'rows.json'
        data.write_text(json.dumps(rows))
        script = self.root / 'search_check.js'
        script.write_text(SEARCH_CHECK_JS)
        out = subprocess.run(['node', str(script), str(Path(station.WEB) / 'app.js'), str(data)], capture_output=True, text=True, check=True)
        got = json.loads(out.stdout)
        self.assertEqual(got['lost'], ['b'])
        self.assertEqual(got['part lost'], ['b'])
        self.assertEqual(got[''], ['a', 'b', 'c'])


if __name__ == '__main__':
    unittest.main()
