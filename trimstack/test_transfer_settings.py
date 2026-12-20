"""PLACE_SETTINGS guard and a real planner call on a recorded part1 hold (development).

Settings guard (always runs): place=True cannot be combined with finger_open, retract_reverse or a retract nudge,
because the planner rejects those combinations. A retract nudge without retract_reverse is flagged too: the planner
ignores that nudge, so the settings would not do what they say.

Planner call (needs environment, otherwise skipped with the reason):
  TRIM_ROOT                 workcell design root (scene.json, approach.xml, parts)
  TRIM_HOLD_RUN             a recorded part1 hold run directory with trajectory.npz (holdD-S15 is used by the bench)
  TRIM_CANDIDATE_LIB        grasp candidate library json (part1)
  TRIM_CANDIDATE_ID         candidate id to plan from (the bench's part1 candidate)
No workstation paths are written in this file.
Run: python -m unittest trimstack.test_transfer_settings
"""
import json
import os
import pathlib
import unittest

import numpy as np

from trimstack import transfer_place as tp


def _settings_violations(settings):
    bad = []
    if settings.get('place'):
        if settings.get('finger_open') is not None:
            bad.append('finger_open with place=True')
        if settings.get('retract_reverse'):
            bad.append('retract_reverse with place=True')
        if float(settings.get('retract_nudge_m') or 0.) > 0:
            bad.append('retract nudge with place=True')
    if float(settings.get('retract_nudge_m') or 0.) > 0 and not settings.get('retract_reverse'):
        bad.append('retract nudge ignored without retract_reverse')
    return bad


class SettingsGuard(unittest.TestCase):
    def test_no_forbidden_combination(self):
        self.assertEqual(_settings_violations(tp.PLACE_SETTINGS), [])

    def test_guard_detects_forbidden_combination(self):
        bad = dict(tp.PLACE_SETTINGS, place=True, finger_open=(1., .5, 1.), retract_reverse=True, retract_nudge_m=.001)
        self.assertEqual(len(_settings_violations(bad)), 3)

    def test_bench_validated_release_is_non_place(self):
        self.assertFalse(tp.PLACE_SETTINGS['place'])
        self.assertEqual(tp.PLACE_ZC_PART1_D01, 1.1232)


class PlannerCall(unittest.TestCase):
    def setUp(self):
        need = ['TRIM_ROOT', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB', 'TRIM_CANDIDATE_ID']
        missing = [k for k in need if not os.environ.get(k)]
        if missing:
            self.skipTest('planner call needs environment: ' + ', '.join(missing))
        self.root = os.environ['TRIM_ROOT']
        hold = pathlib.Path(os.environ['TRIM_HOLD_RUN'])
        if not (hold / 'trajectory.npz').exists():
            self.skipTest('recorded hold not found at TRIM_HOLD_RUN (no trajectory.npz)')
        self.hold = hold

    def test_planner_accepts_settings_on_recorded_hold(self):
        import mujoco as mj
        from trimstack.engine import model, scene_for
        from trimstack.insert_plan import InsertPlanner
        z = np.load(self.hold / 'trajectory.npz', allow_pickle=True)
        qf = np.asarray(z['final_qpos'], float)
        m = model(scene_for('S15', 'standard', True, self.root))
        d = mj.MjData(m)
        d.qpos[:] = qf
        mj.mj_kinematics(m, d)
        Tw = np.eye(4)
        Tw[:3, :3] = d.xmat[m.body('right_wrist_yaw_link').id].reshape(3, 3)
        Tw[:3, 3] = d.xpos[m.body('right_wrist_yaw_link').id]
        Tp = np.eye(4)
        Tp[:3, :3] = d.xmat[m.body('part_S15').id].reshape(3, 3)
        Tp[:3, 3] = d.xpos[m.body('part_S15').id]
        T_wrist_part = np.linalg.inv(Tw) @ Tp
        cands = json.loads(pathlib.Path(os.environ['TRIM_CANDIDATE_LIB']).read_text())['candidates']
        cand = next((c for c in cands if c['id'] == os.environ['TRIM_CANDIDATE_ID']), None)
        if cand is None:
            self.skipTest('TRIM_CANDIDATE_ID not in the candidate library')
        base = tp.base_estimate(0.51, 0.0725, 0.0)
        arm_order = InsertPlanner(self.root, 'D01', base, torso_align=np.array([-0.2, 0., 0.]),
                                  torso_end=np.array([0.85, 0.30, 0.40]), z_c=tp.PLACE_ZC_PART1_D01,
                                  part_id='part1').arm.order
        segs, rep = tp.plan_insert(self.root, base, T_wrist_part, qf[7:50], cand, arm_order,
                                   dest_slot='D01', part_id='part1')
        self.assertIsInstance(segs, list)
        self.assertGreater(len(segs), 0)
        # The policy plans from the exported design tree, not TRIM_ROOT; that tree has no slot 'compatible'
        # field, which made every placement setup raise in the engine (loaded run fix-s9312).
        import tempfile
        from trimstack.sensor_contract import design_tree
        with tempfile.TemporaryDirectory() as tmp:
            design = design_tree(self.root, pathlib.Path(tmp) / 'design', all_racks=True)
            segs2, _ = tp.plan_insert(design, base, T_wrist_part, qf[7:50], cand, arm_order,
                                      dest_slot='D01', part_id='part1')
        self.assertGreater(len(segs2), 0)


@unittest.skipUnless(os.environ.get('TRIM_ROOT'), 'needs TRIM_ROOT')
class PolicyDesignTree(unittest.TestCase):
    def test_insert_planner_accepts_policy_design_tree(self):
        import tempfile
        from trimstack.insert_plan import InsertPlanner
        from trimstack.sensor_contract import design_tree
        base = tp.base_estimate(0.51, 0.0725, 0.0)
        with tempfile.TemporaryDirectory() as tmp:
            design = design_tree(os.environ['TRIM_ROOT'], pathlib.Path(tmp) / 'design', all_racks=True)
            InsertPlanner(design, 'D01', base, z_c=tp.PLACE_ZC_PART1_D01, part_id='part1')

    def test_full_tree_still_checks_compatibility(self):
        from trimstack.insert_plan import InsertPlanner
        base = tp.base_estimate(0.51, 0.0725, 0.0)
        with self.assertRaisesRegex(ValueError, 'not an insertion opening'):
            InsertPlanner(os.environ['TRIM_ROOT'], 'D01', base, part_id='part3')


if __name__ == '__main__':
    unittest.main()
