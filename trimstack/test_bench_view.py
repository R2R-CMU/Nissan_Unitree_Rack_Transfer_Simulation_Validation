"""Placement bench listing (read only): milestone summaries, tolerance to partial files, store order and caching.
Run with  <runtime python> -B -m unittest trimstack.test_bench_view
Fixtures are synthetic and written to a temporary directory only.
"""
import json, os, tempfile, time, unittest
from unittest import mock
from pathlib import Path

from . import bench_view as bv


def full_result(**over):
    d = dict(label='milestone-x-1', slot='D01', seed=9312, placed=False, milestone=True,
             failed=['correct_opening', 'inside', "stand: {'t': 10.3, 'stage': 'failed', 'reason': 'fall'}"],
             executed_plan=dict(stages=['raise trim', 'align at mouth', 'insert'], failure=None),
             segments=[dict(stage='raise trim'), dict(stage='align at mouth'), dict(stage='insert')],
             reestimate=dict(mode='fused', frames=[dict(t=8.2, truth_evaluation_only=dict(err_mm=1.5, err_deg=0.3)),
                                                   dict(t=8.4, truth_evaluation_only=dict(err_mm=3.25, err_deg=1.25))]),
             no_truth_plan=False)
    d.update(over)
    return d


class SummarizeTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def write(self, name, text):
        p = self.root / name
        p.write_text(text if isinstance(text, str) else json.dumps(text))
        return p

    def test_full_truth_seeded_result(self):
        p = self.write('milestone-x-1.json', full_result())
        r = bv.summarize(p, 'milestone-x-1', 1700000000.0)
        self.assertEqual(r['status'], 'not placed')
        self.assertEqual(r['plan_source'], 'truth-seeded')
        self.assertEqual(r['seed'], 9312)
        self.assertEqual(r['stages'], ['raise trim', 'align at mouth', 'insert'])
        self.assertIsNone(r['execution_failure'])
        self.assertEqual(len(r['failed']), 3)
        self.assertEqual(r['estimator_error'], dict(source='re-estimate frame', err_mm=3.25, err_deg=1.25))
        self.assertFalse(r['part_trace'])
        self.assertEqual(r['store'], 'development')

    def test_no_truth_and_part_trace(self):
        self.write('milestone-y-2_part_trace.json', [])
        self.write('milestone-y-2.json', full_result(no_truth_plan=True, grasp_estimate=dict(
            truth_evaluation_only=dict(err_mm=2.0, err_deg=float('nan')))))
        p = self.root / 'milestone-y-2.json'
        r = bv.summarize(p, 'milestone-y-2', 0.0)
        self.assertEqual(r['plan_source'], 'no-truth')
        self.assertTrue(r['part_trace'])
        self.assertEqual(r['estimator_error'], dict(source='grasp estimate', err_mm=2.0, err_deg=None))

    def test_plan_refused_record(self):
        p = self.write('milestone-z-3.json', dict(label='milestone-z-3', plan_failed='rack or self collision: target'))
        r = bv.summarize(p, 'milestone-z-3', 0.0)
        self.assertEqual(r['status'], 'plan refused')
        self.assertEqual(r['plan_source'], 'not recorded')
        self.assertIsNone(r['seed'])
        self.assertEqual(r['stages'], [])
        self.assertIsNone(r['estimator_error'])

    def test_partial_and_foreign_files_are_skipped(self):
        for body in ['{"placed": tru', '[1, 2]', '"text"', dict(label='other')]:
            p = self.write('milestone-bad-4.json', body)
            self.assertIsNone(bv.summarize(p, 'milestone-bad-4', 0.0), body)
        self.assertIsNone(bv.summarize(self.root / 'milestone-missing-5.json', 'milestone-missing-5', 0.0))

    def test_odd_field_types_do_not_crash(self):
        p = self.write('milestone-odd-6.json', full_result(seed='9312', slot=7, failed='not a list',
                                                          executed_plan=['x'], reestimate=None, placed=1))
        r = bv.summarize(p, 'milestone-odd-6', 0.0)
        self.assertEqual(r['slot'], '?')
        self.assertIsNone(r['seed'])
        self.assertEqual(r['failed'], [])
        self.assertEqual(r['stages'], ['raise trim', 'align at mouth', 'insert'])   # from segments
        self.assertEqual(r['planned_not_run'], [])
        self.assertEqual(r['status'], 'unknown')
        self.assertIsNone(r['estimator_error'])

    def test_grasp_estimate_of_wrong_type_does_not_drop_row(self):
        p = self.write('milestone-list-7.json', full_result(grasp_estimate=[1, 2]))
        r = bv.summarize(p, 'milestone-list-7', 0.0)
        self.assertIsNotNone(r)
        self.assertEqual(r['estimator_error']['source'], 're-estimate frame')


class ScannerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.base = Path(self.tmp.name)
        self.now = [0.0]
        self.scanner = bv.Scanner(ttl=30.0, clock=lambda: self.now[0])
        self.store_a = self.base / 'a'
        self.store_b = self.base / 'b'
        self.store_a.mkdir()
        self.store_b.mkdir()

    def tearDown(self):
        self.tmp.cleanup()

    def put(self, root, name, body):
        (root / name).write_text(body if isinstance(body, str) else json.dumps(body))

    def test_lists_milestones_and_skips_bad_names(self):
        self.put(self.store_a, 'milestone-one-1.json', full_result())
        self.put(self.store_a, 'milestone-one-1_part_trace.json', [])
        self.put(self.store_a, 'milestone-two-2.json', '{"plan_failed": "x"')      # partial
        self.put(self.store_a, 'milestone bad.json', full_result())               # not a valid name
        out = self.scanner.rows([self.store_a])
        self.assertEqual(out['label'], bv.LABEL)
        self.assertEqual(sorted(r['id'] for r in out['runs']), ['milestone-one-1', 'milestone-two-2'])
        partial = [r for r in out['runs'] if r['id'] == 'milestone-two-2'][0]
        self.assertEqual(partial['status'], 'summary unavailable')      # a failed or partial run is shown, not dropped
        self.assertTrue(partial['reason'].startswith('unreadable or incomplete'))

    def test_first_store_wins_and_invalid_first_copy_falls_through(self):
        self.put(self.store_a, 'milestone-dup-1.json', full_result(seed=1))
        self.put(self.store_b, 'milestone-dup-1.json', full_result(seed=2))
        self.put(self.store_a, 'milestone-part-2.json', '{')
        self.put(self.store_b, 'milestone-part-2.json', dict(plan_failed='refused'))
        runs = {r['id']: r for r in self.scanner.rows([self.store_a, self.store_b])['runs']}
        self.assertEqual(runs['milestone-dup-1']['seed'], 1)
        self.assertEqual(runs['milestone-part-2']['status'], 'plan refused')

    def test_listing_is_cached_then_refreshed_and_unreadable_root_is_ignored(self):
        self.put(self.store_a, 'milestone-c-1.json', full_result())
        first = self.scanner.rows([self.store_a, self.base / 'missing'])
        self.assertEqual(len(first['runs']), 1)
        self.put(self.store_a, 'milestone-d-2.json', full_result())
        self.assertEqual(self.scanner.rows([self.store_a])['runs'], first['runs'])   # within the TTL: cached scan
        self.now[0] = 31.0
        self.assertEqual(len(self.scanner.rows([self.store_a])['runs']), 2)

    def test_file_change_is_reparsed_and_deleted_file_dropped(self):
        p = self.store_a / 'milestone-e-1.json'
        moved = self.base / 'moved.json'
        self.put(self.store_a, 'milestone-e-1.json', full_result(seed=5))
        self.assertEqual(self.scanner.rows([self.store_a])['runs'][0]['seed'], 5)
        self.put(self.store_a, 'milestone-e-1.json', full_result(seed=7))
        self.now[0] = 40.0
        self.assertEqual(self.scanner.rows([self.store_a])['runs'][0]['seed'], 7)
        os.replace(p, moved)
        self.now[0] = 80.0
        self.assertEqual(self.scanner.rows([self.store_a])['runs'], [])
        self.assertEqual(self.scanner.files, {})


class OracleTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_oracle_row_refused_replan_and_fall(self):
        body = full_result(no_truth_plan=False, oracle_diagnostic='oracle diagnostic, not policy (uses true part pose)',
                           reestimate=dict(action='replan refused: remaining segments run as planned',
                                           replan_reason='retract reversed: no common opening'),
                           stand=dict(fall_t=10.569, stand_fail=dict(t=10.34, stage='failed', reason='fall (sensor tilt)')))
        p = self.root / 'oracle-replan-9312.json'
        p.write_text(json.dumps(body))
        r = bv.summarize(p, 'oracle-replan-9312', 0.0)
        self.assertEqual(r['kind'], 'oracle')
        self.assertEqual(r['label'], bv.ORACLE_LABEL)
        self.assertEqual(r['replan'], dict(refused=True, action='replan refused: remaining segments run as planned',
                                           reason='retract reversed: no common opening'))
        self.assertEqual(r['fall'], dict(failure=dict(t=10.34, reason='fall (sensor tilt)'), fall_t=10.57))

    def test_marker_makes_any_file_an_oracle_row(self):
        p = self.root / 'milestone-orc.json'
        p.write_text(json.dumps(full_result(oracle_diagnostic=bv.ORACLE_LABEL)))
        r = bv.summarize(p, 'milestone-orc', 0.0)
        self.assertEqual((r['kind'], r['label']), ('oracle', bv.ORACLE_LABEL))

    def test_paths_in_free_text_are_redacted(self):
        p = self.root / 'milestone-path-1.json'
        p.write_text(json.dumps(dict(plan_failed='open /opt/stores/run-dev-x/y failed')))
        r = bv.summarize(p, 'milestone-path-1', 0.0)
        self.assertNotIn('/opt/', r['plan_refused'])
        self.assertNotIn('run-dev-x', r['plan_refused'])

    def test_policy_row_kind_and_no_fall_record(self):
        p = self.root / 'milestone-p-1.json'
        p.write_text(json.dumps(full_result()))
        r = bv.summarize(p, 'milestone-p-1', 0.0)
        self.assertEqual((r['kind'], r['label']), ('policy', bv.LABEL))
        self.assertIsNone(r['replan'])
        self.assertIsNone(r['fall'])

    def test_scan_lists_oracle_and_skips_its_part_trace(self):
        store = self.root / 's'
        store.mkdir()
        (store / 'oracle-replan-9312.json').write_text(json.dumps(full_result()))
        (store / 'oracle-replan-9312_part_trace.json').write_text('[]')
        (store / 'milestone-q-2.json').write_text(json.dumps(full_result()))
        out = bv.Scanner().rows([store])
        self.assertEqual(sorted((r['id'], r['kind']) for r in out['runs']),
                         [('milestone-q-2', 'policy'), ('oracle-replan-9312', 'oracle')])
        self.assertEqual(out['oracle_label'], bv.ORACLE_LABEL)


class ContentDiscoveryTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_any_json_with_bench_keys_is_listed_by_content(self):
        (self.store / 'slowraise-policy-9312.json').write_text(json.dumps(full_result()))
        (self.store / 'slowraise-oracle-9312.json').write_text(json.dumps(full_result(oracle_diagnostic=bv.ORACLE_LABEL)))
        out = {r['id']: r['kind'] for r in bv.Scanner().rows([self.store])['runs']}
        self.assertEqual(out, {'slowraise-policy-9312': 'policy', 'slowraise-oracle-9312': 'oracle'})

    def test_logs_traces_and_unrelated_json_are_skipped(self):
        (self.store / 'run-log.json').write_text(json.dumps(full_result()))
        (self.store / 'x_part_trace.json').write_text(json.dumps(full_result()))
        (self.store / 'config.json').write_text(json.dumps(dict(slot='S13', seed=1)))
        (self.store / 'big-other.json').write_text(json.dumps(dict(filler=['x' * 1000] * 200)))   # large, no bench keys
        self.assertEqual(bv.Scanner().rows([self.store])['runs'], [])
        self.assertFalse(bv.head_says_bench(self.store / 'big-other.json'))

    def test_raise_creep_and_base_error_fields(self):
        p = self.store / 'slowraise-policy-9312.json'
        p.write_text(json.dumps(full_result(raise_path=dict(seconds=3.3, samples=40),
                                            base_comp=dict(log=[[11.8, 121.105, 22.907, True, 'capped at the bound'],
                                                                [12.82, 165.1, 23.3, True, 'x']], plan_t_s=4.7),
                                            static_hold_stages=[dict(stage='hold', slip_last1s_creep_mm=0.42),
                                                                dict(stage='hold2', slip_last1s_creep_mm=0.9)])))
        r = bv.summarize(p, 'slowraise-policy-9312', 0.0)
        self.assertEqual(r['raise_s'], 3.3)
        self.assertEqual(r['creep_mm'], 0.9)
        self.assertEqual(r['base_error'], dict(none=False, t=11.8, mm=121.105, deg=22.907, capped=True, note='capped at the bound'))

    def test_missing_fields_are_none(self):
        p = self.store / 'milestone-plain-1.json'
        p.write_text(json.dumps(full_result(base_comp=dict(log=[]), static_hold_stages=None)))
        r = bv.summarize(p, 'milestone-plain-1', 0.0)
        self.assertIsNone(r['raise_s'])
        self.assertIsNone(r['creep_mm'])
        self.assertEqual(r['base_error'], dict(none=True))
        q = self.store / 'milestone-plain-2.json'
        q.write_text(json.dumps(full_result(static_hold_stages=5, base_comp=None, raise_path=dict(seconds=10 ** 400))))
        r2 = bv.summarize(q, 'milestone-plain-2', 0.0)
        self.assertIsNone(r2['creep_mm'])
        self.assertIsNone(r2['base_error'])
        self.assertIsNone(r2['raise_s'])

    def test_diagnostic_instruments_are_not_listed(self):
        (self.store / 'diag-rigid-9312.json').write_text(json.dumps(full_result(diag_label='diagnostic instrument; not a result', placed=None, scored=False)))
        self.assertEqual(bv.Scanner().rows([self.store])['runs'], [])


def sample(t, stage, part, hand=(0.0, 0.0, 0.0), quat=(1.0, 0.0, 0.0, 0.0), rack=None):
    return dict(t=t, stage=stage, part_pos_mm=list(part), hand_pos_mm=list(hand), hand_quat=list(quat),
                part_quat=list(quat), part_rack=rack or [])


class PartLossRuleTest(unittest.TestCase):
    """Rule: offset from the first sample (hand frame), deviation > LOST_MM in a judged stage before any release stage."""

    def rec(self, rl, **extra):
        return dict(full_result(rack_log=rl), **extra)

    def test_loss_during_pre_release_stage_with_contact(self):
        rack = [dict(geoms=['target_divider_D07', 'part_S15_h5'], body_part_side='part_S15', pos_mm=[0, 0, 0])]
        rl = [sample(0.0, 'stand', (300, 0, 900)),
              sample(7.0, 'raise trim', (300, 0, 905)),
              sample(7.35, 'raise trim', (300, 0, 905), rack=rack),
              sample(7.5, 'raise trim', (600, 0, 800))]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual(out['state'], 'lost')
        self.assertEqual(out['label'], 'Part lost at t = 7.50 s during raise trim')
        self.assertEqual(out['contact'], dict(t=7.35, geoms=['target_divider_D07', 'part_S15_h5'], body='part_S15'))

    def test_release_stage_separation_is_not_a_loss(self):
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(5.0, 'release', (900, 0, 500)),
              sample(6.0, 'free settle', (900, 0, 40))]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual(out['state'], 'none')
        self.assertEqual(out['end'], 'ended on the floor')
        self.assertEqual(out['shift']['mm'], 0.0)   # only the pre-release samples count for the shift

    def test_hand_frame_rotation_keeps_held_part_stable(self):
        import math
        c, sn = math.cos(math.pi / 4), math.sin(math.pi / 4)
        q = [c, 0.0, 0.0, sn]                       # hand yawed 90 degrees about z
        hand = (0.0, 0.0, 900.0)
        # the part is 300 mm along the hand x axis: world offset (0, 300, 0) after the yaw
        held = [sample(0.0, 'stand', (0, 300, 900), hand=hand, quat=q),
                sample(1.0, 'align at mouth', (0, 300, 900), hand=hand, quat=q)]
        self.assertEqual(bv.part_loss(self.rec(held))['state'], 'none')
        # a part that stays put in the world while the hand yaws is a loss (hand-frame offset changes by 424 mm)
        slipped = [sample(0.0, 'stand', (0, 300, 900), hand=hand, quat=q),
                   sample(1.0, 'align at mouth', (300, 0, 900), hand=hand, quat=q)]
        self.assertEqual(bv.part_loss(self.rec(slipped))['state'], 'lost')

    def test_release_latch_and_push_and_limp_are_not_losses(self):
        push = [sample(0.0, 'stand', (300, 0, 900)), sample(5.0, 'align at mouth', (300, 0, 900)),
                sample(6.0, 'release', (900, 0, 500)), sample(7.0, 'settle', (900, 0, 480)),
                sample(8.0, 'push', (800, 0, 480))]
        self.assertEqual(bv.part_loss(self.rec(push))['state'], 'none')
        limp = [sample(0.0, 'stand', (300, 0, 900)), sample(5.0, 'limp', (900, 0, 500)),
                sample(6.0, 'hold', (900, 0, 480))]
        self.assertNotEqual(bv.part_loss(self.rec(limp))['state'], 'lost')

    def test_loss_during_stall_backout_is_judged(self):
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(3.0, 'stall backout', (600, 0, 900))]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual(out['label'], 'Part lost at t = 3.00 s during stall backout')

    def test_lower_then_release_and_static_hold_are_judged(self):
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'lower', (600, 0, 900)),
              sample(2.0, 'release', (600, 0, 900))]
        self.assertEqual(bv.part_loss(self.rec(rl))['label'], 'Part lost at t = 1.00 s during lower')
        rl2 = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'static hold 45', (600, 0, 900))]
        self.assertEqual(bv.part_loss(self.rec(rl2))['label'], 'Part lost at t = 1.00 s during static hold 45')

    def test_shifted_but_held_is_not_lost(self):
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'insert', (300 + 75, 0, 900)),
              sample(2.0, 'insert', (300 + 60, 0, 900)), sample(3.0, 'release', (300 + 60, 0, 900))]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual(out['state'], 'none')
        self.assertEqual(out['shift']['mm'], 75.0)
        self.assertEqual(out['shift_label'], 'Part shifted in the hand: max 75.0 mm / 0.0 deg before release')
        self.assertIsNone(out['end'])

    def test_drop_passing_150_mm_is_lost_and_shift_stops_at_contact(self):
        rack = [dict(geoms=['target_divider_D07', 'part_S15_h5'], body_part_side='part_S15', pos_mm=[0, 0, 0])]
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'raise trim', (340, 0, 900)),
              sample(2.0, 'raise trim', (300, 0, 900), rack=rack), sample(3.0, 'insert', (300 + 200, 0, 900)),
              sample(4.0, 'insert', (300 + 200, 0, 40))]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual(out['label'], 'Part lost at t = 3.00 s during insert')
        self.assertEqual(out['shift']['scope'], 'up to first rack contact')
        self.assertEqual(out['shift']['mm'], 40.0)
        self.assertEqual(out['end'], 'ended on the floor')

    def test_relative_rotation_angle_is_measured(self):
        import math
        c, sn = math.cos(math.radians(7.5)), math.sin(math.radians(7.5))   # quaternion half angle: 15 deg rotation
        rl = [dict(sample(0.0, 'stand', (300, 0, 900)), part_quat=[1.0, 0.0, 0.0, 0.0]),
              dict(sample(1.0, 'insert', (300, 0, 900)), part_quat=[c, 0.0, 0.0, sn])]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual(out['shift']['deg'], 15.0)
        self.assertEqual(out['shift']['mm'], 0.0)

    def test_lost_window_ends_at_earlier_of_contact_and_loss(self):
        rack = [dict(geoms=['target_divider_D07', 'part_S15_h5'], body_part_side='part_S15', pos_mm=[0, 0, 0])]
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'insert', (320, 0, 900), rack=rack),
              sample(2.0, 'insert', (300 + 200, 0, 900))]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual((out['state'], out['shift']['scope'], out['shift']['mm']), ('lost', 'up to first rack contact', 20.0))
        no_contact = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'insert', (300 + 200, 0, 900))]
        out2 = bv.part_loss(self.rec(no_contact))
        self.assertEqual((out2['state'], out2['shift']['scope']), ('lost', 'up to the loss'))

    def test_explicit_loss_selects_the_lost_window(self):
        rack = [dict(geoms=['a', 'b'], body_part_side='part_S15', pos_mm=[0, 0, 0])]
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'insert', (320, 0, 900), rack=rack),
              sample(2.0, 'insert', (420, 0, 900))]
        out = bv.part_loss(dict(self.rec(rl), part_lost=dict(lost=True, t_lost=2.0)))
        self.assertEqual(out['state'], 'lost')
        self.assertEqual(out['shift']['mm'], 20.0)
        self.assertEqual(out['shift']['scope'], 'up to first rack contact')

    def test_explicit_time_wins_over_a_later_derived_loss(self):
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'insert', (320, 0, 900)),
              sample(2.0, 'insert', (420, 0, 900)), sample(3.0, 'insert', (500, 0, 900))]
        out = bv.part_loss(dict(self.rec(rl), part_lost=dict(lost=True, t_lost=1.0)))
        self.assertEqual(out['label'], 'Part lost at t = 1.00 s')
        self.assertEqual((out['shift']['mm'], out['shift']['scope']), (20.0, 'up to the loss'))

    def test_standoff_stages_are_judged_and_not_run_stages_marked(self):
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'raise trim', (300, 0, 900)),
              sample(2.0, 'step-in', (300 + 20, 0, 900)), sample(3.0, 'stop hold', (300 + 30, 0, 900))]
        d = dict(full_result(rack_log=rl), segments=[dict(stage='stand'), dict(stage='raise trim'),
                                                     dict(stage='step-in'), dict(stage='stop hold')],
                 executed_plan=dict(stages=['raise trim', 'align at mouth', 'insert'], failure=None),
                 standoff=dict(walk=dict(status='failed', skill_result=dict(reason='move timeout'))),
                 stand=dict(fall_t=12.5791))
        out = bv.part_loss(d)
        self.assertEqual(out['shift']['mm'], 30.0)
        p = Path(tempfile.mkdtemp()) / 'milestone-so-1.json'
        p.write_text(json.dumps(d))
        row = bv.summarize(p, 'milestone-so-1', 0.0)
        self.assertEqual(row['stages'], ['stand', 'raise trim', 'step-in', 'stop hold'])
        self.assertEqual(row['planned_not_run'], ['align at mouth', 'insert'])
        self.assertEqual(row['standoff'], dict(label='stand-off raise, no insertion attempted', walk_status='failed',
                                               walk_reason='move timeout', fall_t=12.58))

    def test_contact_time_rounding_does_not_change_the_window(self):
        rack = [dict(geoms=['a', 'b'], body_part_side='part_S15', pos_mm=[0, 0, 0])]
        rl = [sample(0.0, 'insert', (300, 0, 900)), sample(1.004, 'insert', (340, 0, 900), rack=rack),
              sample(1.104, 'insert', (600, 0, 900))]
        out = bv.part_loss(self.rec(rl))
        self.assertEqual(out['contact']['t'], 1.0)
        self.assertEqual((out['shift']['mm'], out['shift']['scope']), (40.0, 'up to first rack contact'))

    def test_odd_quaternion_does_not_raise(self):
        rl = [dict(sample(0.0, 'stand', (300, 0, 900)), part_quat=[10 ** 400, 0, 0, 0])]
        out = bv.part_loss(self.rec(rl))
        self.assertIn(out['state'], ('none', 'not_recorded'))

    def test_free_settle_after_refused_replan_is_judged(self):
        rl = [sample(0.0, 'stand', (300, 0, 900)), sample(1.0, 'replan refused hold', (300, 0, 900)),
              sample(2.0, 'free settle', (300, 0, 600))]
        self.assertEqual(bv.part_loss(self.rec(rl))['state'], 'lost')

    def test_explicit_contact_without_rack_log(self):
        out = bv.part_loss(dict(full_result(), part_lost=dict(lost=True, t_lost=4.25, first_rack_contact=4.0)))
        self.assertEqual(out['contact'], dict(t=4.0, geoms=[], body=None))
        out2 = bv.part_loss(dict(full_result(), part_lost=dict(lost=False)))
        self.assertEqual(out2['contact'], None)

    def test_explicit_producer_format(self):
        rl = [sample(0.0, 'stand', (300, 0, 900))]
        lost = dict(full_result(rack_log=rl), part_lost=dict(lost=True, t_lost=4.25, first_rack_contact=4.0, basis='x'))
        self.assertEqual(bv.part_loss(lost)['label'], 'Part lost at t = 4.25 s')
        kept = dict(full_result(rack_log=rl), part_lost=dict(lost=None, t_lost=None))
        self.assertEqual(bv.part_loss(kept)['state'], 'none')
        absent = dict(full_result(), part_lost=dict(lost=False, basis='raise trim, align at mouth'))
        self.assertEqual(bv.part_loss(absent)['state'], 'none_explicit')

    def test_not_recorded_when_rack_log_absent_and_explicit_field_wins(self):
        d = full_result()
        d.pop('rack_log', None)
        self.assertEqual(bv.part_loss(d)['label'], 'not recorded')
        e = dict(full_result(rack_log=[sample(0.0, 'stand', (0, 0, 0))]), part_lost=dict(t=3.2, stage='insert'))
        self.assertEqual(bv.part_loss(e)['label'], 'Part lost at t = 3.20 s during insert')

    def test_check_run_tag_is_marked(self):
        p = Path(tempfile.mkdtemp()) / 'milestone-xchk-1.json'
        p.write_text(json.dumps(full_result()))
        self.assertEqual(bv.summarize(p, 'milestone-xchk-1', 0.0)['check_run'], bv.CHECK_LABEL)

    def test_everything_and_total_are_reported(self):
        store = Path(tempfile.mkdtemp())
        for i in range(bv.LIMIT + 3):
            (store / ('milestone-n-%d.json' % i)).write_text(json.dumps(full_result()))
        sc = bv.Scanner()
        capped = sc.rows([store])
        self.assertEqual((len(capped['runs']), capped['total']), (bv.LIMIT, bv.LIMIT + 3))
        self.assertEqual(len(sc.rows([store], everything=True)['runs']), bv.LIMIT + 3)


class ServoAndLargeFileTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def servo_body(self):
        walk = dict(mode='servo', source='oracle-noise-1x', privileged=True, status='done', corrections=6,
                    moves=[dict(t=9.5, result='failed'), dict(t=14.6, result='failed'), dict(t=20.0, result=None)])
        return full_result(standoff=dict(walk=walk, base_error_vs_present_stand_end=dict(dx_mm=-116.19, dy_mm=-79.64, dyaw_deg=-25.14)))

    def test_servo_record_and_privileged_label(self):
        p = self.store / 'milestone-servo2-oracle-noise-1x-9312.json'
        p.write_text(json.dumps(self.servo_body()))
        r = bv.summarize(p, 'milestone-servo2-oracle-noise-1x-9312', 0.0)
        self.assertEqual(r['diagnostic'], bv.PRIVILEGED_LABEL)
        self.assertEqual(r['servo']['corrections'], 6)
        self.assertEqual((r['servo']['moves'], r['servo']['moves_failed']), (3, 2))
        self.assertEqual(r['servo']['final_error'], dict(dx_mm=-116.19, dy_mm=-79.64, dyaw_deg=-25.14))

    def test_unprivileged_servo_has_no_diagnostic_label(self):
        body = self.servo_body()
        body['standoff']['walk']['privileged'] = False
        p = self.store / 'milestone-servo2-x-1.json'
        p.write_text(json.dumps(body))
        self.assertIsNone(bv.summarize(p, 'milestone-servo2-x-1', 0.0)['diagnostic'])

    def test_large_file_is_pending_then_summarised_by_child_process(self):
        p = self.store / 'milestone-big-1.json'
        p.write_text(json.dumps(full_result()))
        sc = bv.Scanner()
        with mock.patch.object(bv, 'INLINE', 10):
            first = [r for r in sc.rows([self.store])['runs'] if r['id'] == 'milestone-big-1'][0]
            self.assertEqual(first['status'], 'summary pending')
            for _ in range(300):
                time.sleep(0.1)
                row = [r for r in sc.rows([self.store])['runs'] if r['id'] == 'milestone-big-1']
                if row and row[0]['status'] != 'summary pending':
                    break
            self.assertEqual(row[0]['status'], 'not placed')
            self.assertEqual(row[0]['stages'], ['raise trim', 'align at mouth', 'insert'])

    def test_too_large_file_is_listed_as_unavailable(self):
        p = self.store / 'milestone-huge-1.json'
        p.write_text(json.dumps(full_result()))
        with mock.patch.object(bv, 'MAX_BYTES', 10):
            found, reason = bv.inspect(p, 'milestone-huge-1', 0.0)
        self.assertIsNone(found)
        self.assertTrue(reason.startswith('file is'))
        sc = bv.Scanner()
        with mock.patch.object(bv, 'MAX_BYTES', 10):
            row = [r for r in sc.rows([self.store])['runs'] if r['id'] == 'milestone-huge-1'][0]
        self.assertEqual(row['status'], 'summary unavailable')
        self.assertIn('above the', row['reason'])


class RobustScanTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_deeply_nested_bench_file_is_listed_not_fatal(self):
        (self.store / 'milestone-deep-1.json').write_text('{"placed": false, "milestone": true, "x": ' + '[' * 5000 + ']' * 5000 + '}')
        (self.store / 'milestone-good-2.json').write_text(json.dumps(full_result()))
        ids = {r['id']: r['status'] for r in bv.Scanner().rows([self.store])['runs']}
        self.assertEqual(ids['milestone-good-2'], 'not placed')
        self.assertIn('milestone-deep-1', ids)           # shown as unavailable, and the other rows are still listed

    def test_unreadable_file_does_not_blank_the_listing(self):
        bad = self.store / 'milestone-noread-1.json'
        bad.write_text(json.dumps(full_result()))
        (self.store / 'milestone-good-2.json').write_text(json.dumps(full_result()))
        os.chmod(bad, 0)
        try:
            ids = {r['id'] for r in bv.Scanner().rows([self.store])['runs']}
        finally:
            os.chmod(bad, 0o644)
        self.assertIn('milestone-good-2', ids)

    def test_privileged_walk_without_mode_still_labelled(self):
        d = full_result(standoff=dict(walk=dict(privileged=True)))
        self.assertEqual(bv.privileged_servo(d), True)
        self.assertEqual(bv.servo_record(d)['privileged'], True)


if __name__ == '__main__':
    unittest.main()
