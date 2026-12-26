"""TRIM_WAIST_LAW through the real call path: policy.Mission.tick -> carry.Carry.tick (navigation with CarryStepSkill, leg law, waist) -> insert_cont.Continuation with the driver of run B. No simulation step.
RECORDED are, tick by tick from the first one: joint angles, joint speeds, gyro, accelerometer, finger loads (bus.npz), the head picture before the grasp (sensors.npz), the head pictures of the walk (carry/, every second pixel, as navigation
uses them; the rest fit gets each pixel twice instead of the full picture), the wrist pictures (dock_wrist.npz, run_b_wrist_*.npz), the order, the library and the calibration. So the robot always moves as in the run, whatever is commanded here:
the test shows what the program COMMANDS, not what the waist would do with it. Compared with the recorded torques (bus.npz, ctrl). The left arm is left out: the engine folds it itself, after the program.
Needs TRIM_RUN_B_RECORD, TRIM_RUN_B_RECORD_ENV (settings of its start), TRIM_MODELS. Every case is a process of its own of about a minute. Run: python -B -m trimstack.test_waist_mission"""
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

RUN, SETTINGS = os.environ.get('TRIM_RUN_B_RECORD'), os.environ.get('TRIM_RUN_B_RECORD_ENV')
KEEP = ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'NUMPY_MADVISE_HUGEPAGE', 'MUJOCO_GL')
LATER = {'TRIM_LEG_LOAD': '0', 'TRIM_RUN_B_DRIFT_A_MM': '2.5', 'TRIM_RUN_B_DRIFT_B_MM_S': '2', 'TRIM_RUN_B_BODY_MOTION_MM': '1,1,1;1,1,1', 'TRIM_RUN_B_ARM_LAG_MM': '1,1,1'}      # settings that did not exist at that start; they count from leg 1 on
TAKEOVER, LEFT_ARM, ROLL, PITCH = 31060, range(15, 29), 13, 14


def settings(folder, more):
    """Environment of the start of the run; its log files and its store go into folder."""
    from .run_b_old_runs import UP_TO_F1; from .test_run_b_live import Start
    env = dict(x.split('=', 1) for x in Path(SETTINGS).read_text().split('\0') if '=' in x); store = str(Path(RUN).parent)
    env = {k: str(Path(folder) / Path(v).name) if v.startswith(store) else v for k, v in env.items() if k.startswith(('TRIM_', 'PART_')) or k in KEEP}
    env.update({k: os.environ[k] for k in ('PATH', 'HOME') if k in os.environ}); env.update({**LATER, **UP_TO_F1, **{k: Start.GOOD[k] for k in ('TRIM_RUN_B_TURN', 'TRIM_RUN_B_TURN_SOURCE')}}, TRIM_RUN_B_LATE='mark', TMPDIR=str(folder), TRIM_RUN_B_RECORD=RUN, TRIM_RUN_B_RECORD_ENV=SETTINGS); env.pop('TRIM_INSERT_CONSTANT_TEMPLATE', None); env.update(more); return env      # runs up to f2 name an insert template; run B takes none and refuses it


def write_only_in(folder):
    """From here on the interpreter refuses to write, move or delete outside of folder: the settings are those of a real run."""
    ok = (os.path.realpath(folder) + os.sep, '/dev/')

    def hook(event, a):
        writes = event == 'open' and isinstance(a[0], (str, bytes, os.PathLike)) and ((isinstance(a[1], str) and set(a[1]) & set('wax+')) or (isinstance(a[2], int) and a[2] & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC)))
        if writes or event in ('os.remove', 'os.rename', 'os.mkdir', 'os.rmdir', 'os.truncate', 'os.link', 'os.symlink', 'shutil.rmtree'):
            for x in a[:1] if writes or event != 'os.rename' else a[:2]:
                if isinstance(x, (str, bytes, os.PathLike)) and not (os.path.realpath(os.fsdecode(x)) + os.sep).startswith(ok): raise PermissionError('%s outside of the folder of the test: %s' % (event, x))
    sys.addaudithook(hook)


def planted(case, mission):
    """The own part pose is not there, or not finite, when the waist law asks for it. The continuation itself gets the right one."""
    if case not in ('missing', 'not finite'): return
    import numpy as np
    carry, real = mission.carry, mission.carry._own_state

    def own(*a):
        out = real(*a); carry._last_own = None if case == 'missing' else (np.full((4, 4), np.nan),) + carry._last_own[1:]; return out
    carry._own_state = own; carry._cont.insert['state'] = own


def play(out, design, last, case):
    """One process, one case: all ticks up to last, or until the program ends."""
    import numpy as np
    from . import policy
    from .inhand_calibration import load_calibration
    from .sensor_contract import public_job
    run = Path(RUN); meta = json.loads((run / 'order.json').read_text()); config = meta['config']; job, lib = public_job(meta['order'], json.loads((run / 'library.json').read_text())); cal = load_calibration(run / 'inhand_calibration.json')
    mission = policy.Mission(Path(design), job, lib, os.environ['TRIM_MODELS'], policy.settings_for(config), transfer=config['transfer'], dock_inhand=dict(calibration=dict(X=cal['X'], cov=cal['cov'])))
    with np.load(run / 'bus.npz') as z: rows = z['sensors']
    with np.load(run / 'frames.npz') as z: taken = dict(zip(z['ticks'].tolist(), z['frame_s'].tolist()))
    wrist = {}
    for f in [run / 'dock_wrist.npz'] + sorted(run.glob('run_b_wrist_*.npz')):
        with np.load(f) as z: wrist[int(round(float(z['frame_s']) * 1000))] = dict(wrist_depth=z['depth'].copy(), wrist_frame_s=float(z['frame_s']))
    tau, states, reason, live = [], [], '', None
    for k in range(int(last) + 1):
        rgb = depth = None
        if k in taken:
            with np.load(run / 'sensors.npz' if k == 650 else run / 'carry' / ('%05d.npz' % k)) as z: depth, rgb = z['depth'], z['rgb'] if 'rgb' in z.files else None
            if depth.shape == (270, 480): depth = np.repeat(np.repeat(depth, 2, 0), 2, 1)
        r = rows[k]; new = mission.carry is None
        cmd, phase, _, reason, _ = mission.tick(policy.Sample(round(k * .001, 6), r[:43].copy(), r[43:86].copy(), r[86:89].copy(), r[89:92].copy(), rgb, depth, taken.get(k), r[92:94].copy(), **wrist.get(k, {})))
        tau.append(np.array(cmd, float)); carry = mission.carry
        if new and carry is not None: planted(case, mission); live = carry._cont.insert.get('run_b')
        s = (phase, '' if carry is None else carry._cont.state, '' if live is None else live.conn.state)
        if not states or tuple(states[-1][1:]) != s: states.append((k,) + s)
        if reason: break
    np.savez(out, tau=np.array(tau), result=json.dumps(dict(states=states, reason=reason or '', refused='' if live is None else live.conn.reason or '', skill=type(mission.nav.skill).__name__, waist_law='' if live is None else live.summary()['waist_law'])))


@unittest.skipUnless(RUN and SETTINGS, 'needs TRIM_RUN_B_RECORD and TRIM_RUN_B_RECORD_ENV')
class Mission(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        from .test_shared_design import shared_design
        cls.np, cls.design = np, shared_design(RUN); cls.place = tempfile.TemporaryDirectory(prefix='waist_mission_', dir=os.environ.get('TMPDIR')); cls.addClassCleanup(cls.place.cleanup)
        with np.load(Path(RUN) / 'bus.npz') as z: cls.recorded = z['ctrl']
        cls.others = np.setdiff1d(np.arange(43), LEFT_ARM); cls.waist = [ROLL, PITCH]; cls.rest = np.setdiff1d(cls.others, cls.waist)
        cls.off = cls.case('off', 47900); cls.diff = cls.case('diff', 47900, TRIM_WAIST_LAW='diff')

    @classmethod
    def case(cls, name, last, **more):
        folder = Path(cls.place.name) / name.replace(' ', '_'); folder.mkdir(); import trimstack
        start = 'import sys, trimstack; trimstack.__path__[:] = %r; from trimstack import test_waist_mission as T; T.write_only_in(%r); T.play(*sys.argv[1:])' % (list(trimstack.__path__), str(folder))
        r = subprocess.run([sys.executable, '-B', '-W', 'ignore', '-c', start, str(folder / 'out.npz'), str(cls.design), str(last), name], env=settings(folder, more), cwd=str(Path(trimstack.__path__[-1]).parent),
                           capture_output=True, text=True, preexec_fn=lambda: os.sched_setaffinity(0, range(16)))
        if r.returncode: raise AssertionError('%s: %s' % (name, (r.stdout + r.stderr)[-3000:]))
        with cls.np.load(folder / 'out.npz') as z: return z['tau'], json.loads(str(z['result']))

    def same(self, a, b, columns, start=0, end=None):
        a, b = a[start:end][:, columns], b[start:end][:, columns]; self.assertEqual(a.shape, b.shape); self.assertGreater(len(a), 0); d = self.np.where((a.view('u8') != b.view('u8')).any(axis=1))[0]
        self.assertEqual(len(d), 0, 'first different tick %s, largest difference %.3g Nm' % (start + d[0] if len(d) else None, abs(a - b).max()))

    def test_off_is_the_recorded_run(self):
        """Without the switch: every torque of the recorded run, bit for bit, from the first tick of the grasp over the walk and the take-over to 47.9 s, except of the left arm."""
        tau, r = self.off; self.assertEqual((len(tau), r['skill'], r['reason'], r['waist_law']), (47901, 'CarryStepSkill', '', 'off')); self.assertEqual([s[3] for s in r['states'] if s[3]][-3:], ['rest', 'plan', 'stage1'])
        self.assertIn([TAKEOVER, 'Carry walk', 'cont', 'rest'], r['states']); self.same(tau, self.recorded[:len(tau)], self.others)

    def test_diff_changes_only_roll_and_pitch_of_the_waist(self):
        tau, r = self.diff; self.assertEqual((len(tau), r['reason'], r['waist_law']), (47901, '', 'diff')); self.assertEqual(r['states'], self.off[1]['states'])
        self.same(tau, self.off[0], self.others, end=TAKEOVER + 1)                     # the first call is the reference: no jump at the take-over
        self.same(tau, self.off[0], self.rest); d = (tau - self.off[0])[TAKEOVER + 1:, self.waist]; self.assertTrue((d != 0.).any(axis=1).mean() > .99)

    def test_slot_before_stage_1_decides_on_time(self):
        """Not about the waist: the slot of the setting (TRIM_RUN_B_SLOTS_S, third value) through the whole call path. The recorded run had 6.0 s. With 7.0 s the plan starts in the same tick, up to the recorded start of stage 1 every torque is the
        same, and the start is decided exactly 1000 ticks after the recorded one. There the arm of the record is moving already, so the program has to refuse by name: this record cannot show a start after 7.0 s."""
        old = {s[3]: s[0] for s in self.off[1]['states']}; tau, r = self.case('slot', old['stage1'] + 1200, TRIM_RUN_B_SLOTS_S='1.0,1.0,7.0')
        self.assertEqual([(s[3], s[0]) for s in r['states'] if s[3]][-3:], [('rest', TAKEOVER), ('plan', old['plan']), ('refused', old['stage1'] + 1000)]); self.assertRegex(r['refused'], '^start of stage 1: the robot is not at rest: wrist against the feet')
        self.same(tau, self.off[0][:len(tau)], self.others, end=old['stage1'])

    def test_size_and_sign(self):
        """The added torque is the change of the weight on the waist since the take-over, calculated with the function of the law from the recorded joints and attitude (independent inputs, same formula: that one is tested in test_waist_law); and it stands against the sag that the run without the law really had."""
        from . import arm_fk, motion, waist_law as WL
        np = self.np; m = motion._Arm(Path(self.design)).m; kg, com = arm_fk.part_scene_json(str(self.design))
        with np.load(Path(RUN) / 'insert_inputs.npz') as z: first = int(round(float(z['t'][0, 0]) * 1000)); J, Q, W = z['joints'], z['attitude'], z['W'].reshape(-1, 4, 4)
        W = W[TAKEOVER - first]; at = W[:3, :3] @ np.array(com) + W[:3, 3]; g = lambda k: WL.nominal_gravity(m, J[k - first], Q[k - first], kg, at, m.body('right_wrist_yaw_link').id)[1:]; d = (self.diff[0] - self.off[0])[:, self.waist]
        for k in (TAKEOVER, TAKEOVER + 1000, 40000, 43000, 47000, 47900): self.assertLess(np.abs(d[k] - (g(k) - g(TAKEOVER))).max(), 1e-9, k)
        q = [int(m.joint(n).qposadr[0]) - 7 for n in WL.OUT_JOINTS]; sag = 600. * (J[47900 - first] - J[TAKEOVER - first])[q]; self.assertGreater(np.abs(d[47900]).min(), 1.5); self.assertLess(np.abs(d[47900] + sag).max(), .15 * np.abs(sag).max())

    def test_part_pose_missing_or_not_finite_at_the_take_over(self):
        """A named refusal: legs, arm and waist go on as without the switch until the hold is over, and no error in the control tick."""
        for case in ('missing', 'not finite'):
            with self.subTest(case):
                tau, r = self.case(case, TAKEOVER + 6000, TRIM_WAIST_LAW='diff'); self.assertRegex(r['refused'], 'waist law .TRIM_WAIST_LAW=diff.: ValueError: own part pose W at the take-over of the legs: ' + case); self.assertIn('waist law', r['reason'])
                self.assertEqual(r['states'][-1][3], 'refused'); self.assertGreater(len(tau), TAKEOVER + 2900); self.assertLess(len(tau), TAKEOVER + 3200); self.same(tau, self.off[0][:len(tau)], self.others); self.assertGreater(self.np.abs(tau[-1][:12]).max(), 1.)


if __name__ == '__main__':
    unittest.main()
