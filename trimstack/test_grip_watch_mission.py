"""Grip watch (TRIM_RUN_B_GRIP_WATCH=1) on the whole call path: policy.Mission.tick -> carry.Carry.tick -> navigation, continuation, run B. No simulation step. The recorded sensor values of a run are played as in test_waist_mission: the robot moves
as recorded, whatever is commanded here, so the test shows what the program COMMANDS after a loss, not what the robot would do.
From the first tick of the grasp to 47.9 s: with the watch on and nothing lost every torque is the recorded one, bit for bit. Planted loss: from a moment on the encoders of the right hand stand at the finger targets (no effort left).
Needs TRIM_RUN_B_RECORD, TRIM_RUN_B_RECORD_ENV, TRIM_MODELS. Every case is a process of its own. Run: python -B -m trimstack.test_grip_watch_mission"""
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from .test_waist_mission import RUN, SETTINGS, TAKEOVER, settings

ON = dict(TRIM_RUN_B_GRIP_WATCH='1', TRIM_INSERT_REC='0')      # the second one: no log of every tick on the disk (logging only)
OTHERS = [j for j in range(43) if not 15 <= j < 29]      # without the left arm, which the engine folds itself


def marks(tau):
    """Eight bytes per tick instead of its torques: equal bits, equal mark. So the files of the cases stay below 1 MB."""
    import numpy as np
    return np.array([int.from_bytes(hashlib.blake2b(np.ascontiguousarray(row).tobytes(), digest_size=8).digest(), 'little') for row in tau], np.uint64)


def plant(folder, from_tick, what):
    """In the child: from this tick on the fingers are empty ('empty'), or not (''). Writes the parts of the walk that were started and the record of the watch."""
    import numpy as np
    from . import policy
    real, seen, n = policy.Mission.tick, [], [0]; save = np.savez
    np.savez = lambda path, *a, **x: save(path, every=marks(x['tau']), others=marks(x['tau'][:, OTHERS]), result=x['result']) if set(x) == {'tau', 'result'} else save(path, *a, **x)

    def tick(self, obs):
        k, c = n[0], self.carry; n[0] += 1
        if what == 'empty' and c is not None and k >= int(from_tick):
            hand = np.array(c.pick.arm.order)[-7:]; obs.joints[hand] = c.target[-7:]
        out = real(self, obs); c = self.carry
        if c is not None:
            act = None if c.nav.act is None else c.nav.act[0]; now = (c.phase, act, c._cont.state)
            if not seen or tuple(seen[-1][1:]) != now: seen.append((k,) + now)
            if out[3] or k % 5000 == 0:
                (Path(folder) / 'walk.json').write_text(json.dumps(dict(seen=seen, reason=out[3], watch=None if c.grip_watch is None else c.grip_watch.record())))
        return out
    policy.Mission.tick = tick


@unittest.skipUnless(RUN and SETTINGS, 'needs TRIM_RUN_B_RECORD and TRIM_RUN_B_RECORD_ENV')
class Mission(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        from .test_shared_design import shared_design
        cls.np, cls.design = np, shared_design(RUN); cls.place = tempfile.TemporaryDirectory(prefix='grip_mission_', dir=os.environ.get('TMPDIR')); cls.addClassCleanup(cls.place.cleanup)
        with np.load(Path(RUN) / 'bus.npz') as z: cls.recorded = marks(z['ctrl'][:, OTHERS])
        cls.tau, cls.r, cls.walk = cls.case('on', 47900)

    @classmethod
    def case(cls, name, last, from_tick=0, what='', **more):
        folder = Path(cls.place.name) / name; folder.mkdir(); import trimstack
        start = 'import sys, trimstack; trimstack.__path__[:] = %r; from trimstack import test_waist_mission as T, test_grip_watch_mission as G; G.plant(%r, %d, %r); T.write_only_in(%r); T.play(*sys.argv[1:])' % (list(trimstack.__path__), str(folder), from_tick, what, str(folder))
        r = subprocess.run([sys.executable, '-B', '-W', 'ignore', '-c', start, str(folder / 'out.npz'), str(cls.design), str(last), name], env=settings(folder, dict(ON, **more)), cwd=str(Path(trimstack.__path__[-1]).parent), capture_output=True, text=True, preexec_fn=lambda: os.sched_setaffinity(0, range(16)))
        if r.returncode: raise AssertionError('%s: %s' % (name, (r.stdout + r.stderr)[-3000:]))
        with cls.np.load(folder / 'out.npz') as z: tau, result = dict(every=z['every'], others=z['others']), json.loads(str(z['result']))
        walk, log = (json.loads((folder / f).read_text()) if (folder / f).exists() else {} for f in ('walk.json', 'insert_log.json')); return tau, result, dict(walk, log=log)

    def same(self, tau, end):
        a, b = tau['others'][:end], self.recorded[:end]; d = self.np.where(a != b)[0]; self.assertEqual((len(a), len(d)), (end, 0), 'first different tick %s' % (d[0] if len(d) else None))

    def test_on_and_nothing_lost(self):
        self.assertEqual((len(self.tau['every']), self.r['reason']), (47901, '')); self.same(self.tau, 47901); w = self.walk['watch']; self.assertEqual(w['finding'], ''); self.assertEqual(w['first_effort_nm'], w['pick_effort_nm'])
        self.assertGreater(min(v[0] for v in w['smallest_nm'].values()), .1); print('smallest effort [Nm] and its time:', w['smallest_nm'], '| ticks', w['ticks']); print('parts of the walk:', self.walk['seen'])

    def lost(self, name, tick, control_to=None, last=60000):
        """A loss from this tick on: named at the 65th tick of it, in the end text and in the log of the run, and nothing else ends the run. Up to the loss every torque as recorded. control_to: the same loss without the watch (the empty fingers
        change the finger torques by themselves); up to this tick every torque is the same, so what was moving at the finding is finished as without it."""
        tau, r, w = self.case(name, last, tick, 'empty'); found = tick + 64; end = len(tau['every']) - 1; reason = 'opposed finger load lost at %.3f s' % (found * 1e-3)
        after = [x for x in w['seen'] if x[0] > found and x[3] != 'done']; before = [x for x in w['seen'] if x[0] <= found][-1]; live = w['log'].get('run_b') or {}; watch = live.get('grip_watch') or {}
        print(name, '| at the loss', before, '| after it', after, '| end', end, r['reason'], '| log:', live.get('state'), live.get('end_kind'), live.get('error'), watch.get('finding'))
        self.same(tau, tick); self.assertTrue(r['reason'].startswith('FAILED: run B refused by name: ' + reason), r['reason']); self.assertNotIn('ended by', r['reason']); self.assertEqual(w['log'].get('reason'), r['reason'])
        self.assertNotIn('error', live); self.assertEqual((watch['finding'][:len(reason)], watch['loss'], live['end_kind'], live['errors']), (reason, True, 'rule', [])); self.assertEqual([x['seg'] for x in live['played'] if x['t0'] > found * 1e-3], [])
        if control_to is not None:
            self.assertGreater(control_to, found + 100); off = self.case(name + '_control', control_to - 1, tick, 'empty', TRIM_RUN_B_GRIP_WATCH='0'); self.assertIsNone(off[2].get('watch')); self.assertEqual((off[1]['reason'], len(off[0]['every'])), ('', control_to))
            other = self.np.where(off[0]['every'] != tau['every'][:control_to])[0]; self.assertEqual(len(other), 0, 'first tick with another torque than without the watch: %s' % other[:1])
        return before, after, end

    def test_lost_in_every_part_of_the_way_to_the_rack(self):
        """Posture: the arm movement is finished as without the watch, the walk does not start, 3 s of standing. First stand: 3 s of standing, no leg. From the leg on: the leg is finished as without the watch, then only standing; run B takes over
        as long after the beginning of the last stand as in the record (flat feet, then the H law is built) and ends after its hold, without a rest measurement, a plan or a path. The stand after the leg is then the last one, so this is earlier than in
        the record; a loss while the H law is built moves the fingers, and the law is built once more. This record has ONE leg and no trim; a second leg and a trim are only in test_grip_watch.Walk, with a stand-in for the skill."""
        from . import insert_cont as IC, run_b_live as RL; hold, again = round(1000 * RL.HOLD_AFTER_S), round(1000 * IC.H_BUILD_S)
        seen = self.walk['seen']; walk = next(x[0] for x in seen if x[1] == 'walk'); legs = [x[0] for x in seen if x[2] == 'walk_hold']; posture = seen[0][0]; self.assertEqual(len(legs), 1); stand = min(x[0] for x in seen if x[2] == 'stand' and x[0] > legs[0]); gate = TAKEOVER - max(x[0] for x in seen if x[2] == 'stand' and x[3] == 'wait'); self.assertTrue(again < gate < 2 * again)
        with self.subTest('posture'): before, after, end = self.lost('posture', posture + 400, control_to=walk); self.assertEqual((before[1], after), ('posture', [])); self.assertAlmostEqual(end, walk + 3000, delta=2)
        with self.subTest('first_stand'): before, after, end = self.lost('first_stand', walk + 300); self.assertEqual((before[1:3], after), (['walk', 'stand'], [])); self.assertAlmostEqual(end, walk + 300 + 64 + 3000, delta=25)
        for name, tick, control, over_at in (('leg_at_its_start', legs[0] + 200, stand, stand + gate), ('leg_near_its_end', stand - 300, stand, stand + gate), ('stand_after_the_leg', stand + 300, None, stand + 300 + 64 + gate), ('waiting', TAKEOVER - 300, None, TAKEOVER + again)):
            with self.subTest(name):
                before, after, end = self.lost(name, tick, control); self.assertEqual((before[2], before[3]), ('walk_hold' if control else 'stand', 'wait')); self.assertTrue(all(x[2] == 'stand' for x in after), after)
                over = [x[0] for x in after if x[3] == 'cont']; self.assertEqual(len(over), 1); self.assertAlmostEqual(over[0], over_at, delta=25); self.assertAlmostEqual(end, over[0] + hold, delta=2)
        with self.subTest('in stage 1'): before, after, end = self.lost('in_stage_1', 44200); self.assertEqual((before[3], after), ('cont', [])); self.assertAlmostEqual(end, 44200 + 64 + hold, delta=2)


if __name__ == '__main__':
    unittest.main()
