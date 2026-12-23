"""S0-16: the arm hold law (armhold_law.py, from dev/body-hold b4cbef99c) on the real call path: build_arm_table, ArmTableLaw.start
and step. The table built on g1_free.xml and on approach.xml (the policy model, first 50 coordinates, no part body) must give the same
torques at the same state within 0.05 Nm. Env: TRIM_ROOT (workcell root with approach.xml and g1_free.xml), TRIM_ARM_PATH (arm path
npz), TRIM_RUN1_TRAJ (run 1 trajectory, the state at 27.645 s). Skips with a printed SKIP if unset."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np  # noqa: E402
import mujoco  # noqa: E402
from trimstack import armhold_law as AH  # noqa: E402
import unittest  # noqa: E402
import types  # noqa: E402

_SKIPS = []


def _skip(*a):
    """A skipped test prints SKIP (never PASS) and is recorded so the main loop does not count it."""
    _SKIPS.append(a); print(*a)

PART_KG = 0.135


def _models(root):
    return (mujoco.MjModel.from_xml_path(os.path.join(root, 'g1_free.xml')),
            mujoco.MjModel.from_xml_path(os.path.join(root, 'approach.xml')))


def _run(model, q0, path, t_take, joints43, imu, wrist):
    table = AH.build_arm_table(model, q0, path['t'], path['q'], path['names'], 0.0, path['t'][-1] + 1.0, wrist, PART_KG,
                               att_weight=1e4, react=True, ki_att=0.5)
    law = AH.ArmTableLaw(model, table, wrist, PART_KG)
    law.start(t_take, joints43, imu, u_prev=np.zeros(12), blend_s=1.5)     # u_prev: the 12 leg torques of the last tick
    return law.step(t_take + 0.5, joints43, np.zeros(43), imu, np.zeros(3), t_ref=t_take + 0.5)


def test_arm_hold_law_same_torques_on_g1_free_and_approach():
    root = os.environ.get('TRIM_ROOT'); arm = os.environ.get('TRIM_ARM_PATH'); traj = os.environ.get('TRIM_RUN1_TRAJ')
    if not (root and arm and traj and os.path.exists(arm) and os.path.exists(traj)):
        _skip('SKIP test_arm_hold_law_same_torques_on_g1_free_and_approach (TRIM_ROOT / TRIM_ARM_PATH / TRIM_RUN1_TRAJ unset)'); return
    mg, ma = _models(root)
    z = np.load(traj, allow_pickle=True); t = z['time']; qp = z['qpos']
    k = int(np.argmin(np.abs(t - 27.645)))
    q0 = qp[k].copy(); joints43 = q0[7:50].copy(); imu = q0[3:7].copy()
    p = np.load(arm, allow_pickle=True)
    path = dict(t=np.asarray(p['t'], float), q=np.asarray(p['q'], float), names=[str(n) for n in p['joint_names']])
    wg = mg.body('right_wrist_yaw_link').id; wa = ma.body('right_wrist_yaw_link').id
    tau_g = np.asarray(_run(mg, q0, path, 0.0, joints43, imu, wg), float)
    tau_a = np.asarray(_run(ma, q0[:50], path, 0.0, joints43, imu, wa), float)
    diff = np.max(np.abs(tau_g - tau_a))
    print('arm hold law, max |tau g1_free - approach| (Nm):', round(float(diff), 4))
    assert np.asarray(tau_g).shape == (12,), 'the table law returns the 12 leg torques (the arm torque is the arm module\'s)'
    assert np.max(np.abs(tau_g)) > 0.1, 'the leg torques must be non-trivial'
    assert np.all(np.isfinite(tau_g)) and np.all(np.isfinite(tau_a))
    assert diff <= 0.05, ('torques differ by more than 0.05 Nm', float(diff))


def test_held_part_com_in_wrist_frame_is_about_run1_value():
    """ec5d2d22c: the CAD centre of mass of the held part, in the wrist frame (W applied), is about (0.298, 0.102, -0.104) m on the
    arm path's W (run 1 row). Env: TRIM_ROOT, TRIM_ARM_PATH."""
    root = os.environ.get('TRIM_ROOT'); arm = os.environ.get('TRIM_ARM_PATH')
    if not (root and arm and os.path.exists(arm)):
        _skip('SKIP test_held_part_com_in_wrist_frame_is_about_run1_value (TRIM_ROOT / TRIM_ARM_PATH unset)'); return
    from trimstack import arm_fk
    _kg, com = arm_fk.part_scene_json(root)
    W = np.asarray(np.load(arm, allow_pickle=True)['W'], float)
    com_w = W[:3, :3] @ np.asarray(com, float) + W[:3, 3]
    print('held part COM in wrist frame (m):', np.round(com_w, 4).tolist())
    assert np.max(np.abs(com_w - np.array([0.298, 0.102, -0.104]))) < 0.01, com_w


class BuildHoldLawParameters(unittest.TestCase):
    """The three balance settings are named parameters; the defaults are the old hard-coded values (bit-identical call)."""
    def _capture(self, **kw):
        import trimstack.armhold_law as AH
        seen = {}
        class Stop(Exception):
            pass
        def fake_table(*a, **k):
            seen.update(k); raise Stop()
        orig = AH.build_arm_table
        AH.build_arm_table = fake_table
        try:
            AH.build_hold_law(types.SimpleNamespace(nq=50), np.zeros((2, 3)), [], np.zeros(43), [1, 0, 0, 0], [0, 0, 0.8], 0, 1.0, np.eye(4),
                              np.zeros(3), **kw)
        except Stop:
            pass
        finally:
            AH.build_arm_table = orig
        return seen

    def test_defaults_are_the_old_values(self):
        import numpy as np
        seen = self._capture()
        self.assertEqual(seen['att_weight'], 1e4); self.assertTrue(seen['react']); self.assertEqual(seen['ki_att'], 0.0)

    def test_flow_values_are_passed_through(self):
        seen = self._capture(att_weight=0.0, react=True, ki_att=0.0)
        self.assertEqual(seen['att_weight'], 0.0); self.assertTrue(seen['react']); self.assertEqual(seen['ki_att'], 0.0)


if __name__ == '__main__':
    for fn in (test_arm_hold_law_same_torques_on_g1_free_and_approach, test_held_part_com_in_wrist_frame_is_about_run1_value):
        n0 = len(_SKIPS); fn()
        if len(_SKIPS) == n0:
            print('PASS', fn.__name__)
