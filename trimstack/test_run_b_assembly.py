"""Assembly of the live run B parts: grip links, turning of the part in the hand, row check of stage 1, wrist parts.
The planner is a stand-in here; the real ones are built in the offline replay of a recorded run.
Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_assembly"""
import unittest
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import run_b_assembly as RA
from . import run_b_live as RL
from . import run_b_planner as RPL
from . import run_b_wrist as RW
from .test_insert_cont import _real_model

MODEL = _real_model()
RULES = {'part_wall': 10., 'part_other_rack': 10., 'part_shelf': 5.}


class FakePlanner:
    """Only what the assembly takes from the planner module; the row check answers with the distances of `mm` (one dict per call)."""
    RULE_MM = RULES

    def __init__(self, mm=()): self.mm, self.W = list(mm), []
    def Geometry(self, design, links): self.links = links; return NS(part_points=lambda: 'points')
    def base_shift_of(self, *a): return np.zeros(6)
    def check_rows(self, geo, q, posture, pos, quat, W, pts):
        self.W.append(W); d = dict({k: 50. for k in RULES}, **self.mm[len(self.W) - 1])
        return {k: dict(min_mm=v, breaches=[3] if v < RULES[k] else [], pair=('part', k), row=3) for k, v in d.items() if v is not None}


def pose(seed):
    r = np.random.default_rng(seed); W = np.eye(4); W[:3, :3] = Rot.from_rotvec(r.normal(size=3)).as_matrix(); W[:3, 3] = r.normal(size=3) * .2
    return W


class Pieces(unittest.TestCase):
    def test_grip_links_go_by_the_name_of_the_finger(self):
        c = lambda *d: dict(contacts=[dict(digit=x) for x in d])
        self.assertEqual(RA.grasp_links(c('thumb', 'index', 'middle', 'index')), ['right_hand_thumb_2_link', 'right_hand_index_1_link', 'right_hand_middle_1_link'])
        self.assertEqual(RA.grasp_links(c('middle')), ['right_hand_middle_1_link'])
        for bad in (c(), c('ring'), {}):
            with self.assertRaisesRegex(ValueError, 'no known link'):
                RA.grasp_links(bad)

    @unittest.skipIf(MODEL is None, 'TRIM_ROOT unset')
    def test_index_and_middle_differ_between_encoders_and_motors(self):
        """Encoders are in the order of the joints, torques in the order of the motors: the same number is another finger. Only names are safe."""
        joint = [MODEL.joint(k).name for k in range(1, MODEL.njnt)]; motor = [MODEL.joint(MODEL.actuator_trnid[i, 0]).name for i in range(MODEL.nu)]
        swapped = [k for k in range(43) if joint[k] != motor[k]]
        self.assertEqual(swapped, [39, 40, 41, 42])
        self.assertTrue(all('middle' in joint[k] and 'index' in motor[k] for k in (39, 40)) and all('index' in joint[k] and 'middle' in motor[k] for k in (41, 42)))
        for links in RA.GRASP_LINK.items():
            self.assertIn(links[0], links[1])                                            # digit name in the link name
            self.assertGreaterEqual(MODEL.body(links[1]).id, 0)

    def test_turning_of_the_part(self):
        W = pose(1); u = RA.TURN_AXIS / np.linalg.norm(RA.TURN_AXIS)
        self.assertTrue(np.allclose(RA.turned(W, 0.), W, atol=1e-15))
        for deg in (2.7, 6.):
            X = RA.turned(W, deg); D = X @ np.linalg.inv(W)
            self.assertTrue(np.allclose(np.degrees(Rot.from_matrix(D[:3, :3]).as_rotvec()), deg * u, atol=1e-9))
            for p in (RA.TURN_POINT_M, RA.TURN_POINT_M + .1 * u):                          # the line through the grip stays where it is
                self.assertTrue(np.allclose(D @ np.r_[p, 1.], np.r_[p, 1.], atol=1e-12))
        front = RA.turned(np.eye(4), 2.7) @ [.45, .056, .008, 1.]                              # a point 0.3 m from the grip along x of the wrist, moved by 10.7 and 8.5 mm
        self.assertTrue(np.allclose(1e3 * (front[:3] - [.45, .056, .008]), [-.31, 10.66, -8.52], atol=.01), 1e3 * (front[:3] - [.45, .056, .008]))
        self.assertEqual(RA.TURN_DEG[0], 0.); self.assertEqual(sorted(RA.TURN_DEG), list(RA.TURN_DEG))

    def check(self, *mm):
        sp = FakePlanner(mm); W = pose(2); s1 = dict(q=np.zeros((5, 8))); st = dict(posture={}, pelvis_pos=np.zeros(3), pelvis_quat=[1., 0., 0., 0.])
        return sp, W, lambda: RA.StageOneCheck(sp, sp.Geometry(None, []))(s1, st, W)

    def test_row_check_asks_for_every_limit_at_every_turning(self):
        sp, W, run = self.check({'part_wall': 12.}, {'part_wall': 11., 'part_shelf': 6.}, {'part_other_rack': 10.})
        self.assertEqual(run(), {'part_wall': 11., 'part_other_rack': 10., 'part_shelf': 6.})                       # the smallest of the three
        self.assertEqual(len(sp.W), 3)
        for have, deg in zip(sp.W, RA.TURN_DEG):
            self.assertTrue(np.allclose(have, RA.turned(W, deg)))
        for k, deg in enumerate(RA.TURN_DEG):
            _, _, run = self.check(*[{'part_other_rack': 9.9} if i == k else {} for i in range(3)])
            with self.assertRaisesRegex(RPL.RBF.PathRefusal, 'turned by %.1f deg since the picture: part_other_rack 9.9 mm, limit 10.0 mm, row 3' % deg):
                run()
        with self.assertRaisesRegex(RuntimeError, 'measured'):
            self.check({'part_wall': None}, {}, {})[2]()                                  # a rule that was not measured is not a pass
        with self.assertRaises(RPL.RBF.PathRefusal):
            self.check({'part_wall': np.nan}, {}, {})[2]()

    def test_wrist_parts(self):
        from . import wrist_fit_bg as WB
        W = pose(3); rec = []; r = dict(ok=True, reason='accepted', T_wrist_part=W, compute_s=1., used_mm=(1., 35.), used_deg=(.1, 6.)); seen = []

        class Job:
            def __init__(self, fit, budget): seen.append((fit, budget)); self.result = None
            def start(self, *a): seen.append(a); self.result = r
        with mock.patch.object(WB, 'WalkEndJob', Job):
            dock, _ = RA.wrist_parts('fit', rec)
            self.assertTrue(np.array_equal(dock('depth', 'joints', 30.5), W)); self.assertEqual(seen, [('fit', RL.DOCK_SLOT_S), ('depth', 'joints', 0., 30.5)])
            for bad in (dict(ok=False, reason='planted'), dict(T_wrist_part=None)):
                r = dict(r, **bad)
                with self.assertRaisesRegex(RW.WristRefusal, 'W refused'):
                    dock('depth', 'joints', 30.5)
        self.assertEqual([(x['picture'], x['ok']) for x in rec], [('dock', True), ('dock', False), ('dock', False)])

    def test_late_estimate_of_a_later_picture_is_judged_by_the_driver(self):
        """The wrist job itself gives nothing when it took longer than its slot; the driver has to see the result to refuse it as late, or to mark it."""
        import time
        W, slot = pose(3), RW.SLOT_S

        class Fit:
            def waiting_point(self, *a): time.sleep(slot + .03); return dict(ok=True, reason='accepted', T_wrist_part=W)
        _, wrist = RA.wrist_parts(Fit(), [])
        for late in ('refuse', 'mark'):
            job = RL.SlotJob('estimate', 1., slot, wrist, ('depth', 'joints', W, 1.))
            if late == 'mark':
                self.assertTrue(np.array_equal(job.take(late), W)); self.assertTrue(job.rec['late'])
            else:
                with self.assertRaisesRegex(RL.Late, 'computing time'):
                    job.take(late)

    def test_refused_fit_gives_no_pose(self):
        """The fit may return the pose that it refused under 'candidate' (for the log): run B takes no pose from it, at neither place."""
        W, rec, asked = pose(3), [], []

        class Fit:
            def walk_end(self, *a, **kw): asked.append('dock'); return dict(ok=False, reason='part covered by something else', T_wrist_part=None, candidate=W, used_mm=(1., 35.), used_deg=(.1, 6.))
            def waiting_point(self, *a, **kw): asked.append('picture'); return dict(ok=False, reason='part covered by something else', T_wrist_part=None, candidate=W, used_mm=(1., 6.), used_deg=(.1, 3.))
        dock, wrist = RA.wrist_parts(Fit(), rec)
        for call in (lambda: dock('depth', 'joints', 30.5), lambda: wrist('depth', 'joints', W, 40.)):
            with self.assertRaisesRegex(RW.WristRefusal, 'W refused: part covered by something else'):
                call()
        self.assertEqual(asked, ['dock', 'picture']); self.assertFalse(any('candidate' in r for r in rec))

    def test_wrist_picture_in_the_feed(self):
        self.assertEqual(RL.wrist_feed(NS(joints=np.zeros(43))), {}); self.assertEqual(RL.wrist_feed(NS(joints=np.zeros(43), wrist_depth=None)), {})
        o = NS(wrist_depth=np.ones((2, 3)), wrist_frame_s=30.56, joints=np.arange(43.), rates=np.zeros(43)); f = RL.wrist_feed(o)
        self.assertEqual((sorted(f), f['wrist_t']), (['wrist_depth', 'wrist_joints', 'wrist_t'], 30.56)); self.assertTrue(set(f) <= set(RL.FEED))
        o.joints[:] = 9.; o.wrist_depth[:] = 9.; self.assertTrue(np.array_equal(f['wrist_joints'], np.arange(43.)) and np.all(f['wrist_depth'] == 1.))      # copies

    def test_further_pictures_are_numbered(self):
        c = NS(_cont=NS(wrist_request=True), t_hold=10., events=[], wrist_out=False)
        RL.further_picture(c, 30.); self.assertEqual((c.wrist_out, c._cont.wrist_request, c.events), (False, True, []))      # the first one belongs to the carry
        c._wrist_asked = True
        for n in (2, 3, 4):
            c._cont.wrist_request = True; RL.further_picture(c, 40. + n); self.assertEqual((c.wrist_out, c._cont.wrist_request), (n, False)); c.wrist_out = False
            RL.further_picture(c, 41. + n); self.assertIs(c.wrist_out, False)                                                 # asked for once
        self.assertEqual(c.events[1], [33., 'run B: wrist picture 3 requested'])

    def test_run_b_lines_of_the_carry(self):
        """The driver is built with switch 1 only, and every line for run B in the control tick stands behind the mark that is set there."""
        import ast, os
        with open(os.path.join(os.path.dirname(os.path.abspath(RA.__file__)), 'carry.py')) as f:
            tree = ast.parse(f.read())
        up = {c: n for n in ast.walk(tree) for c in ast.iter_child_nodes(n)}
        def behind(n):
            out = []
            while n in up:
                if isinstance(up[n], ast.If) and n in up[n].body: out.append(ast.unparse(up[n].test))
                n = up[n]
            return out
        call = {ast.unparse(n.func): n for n in ast.walk(tree) if isinstance(n, ast.Call)}
        self.assertEqual([ast.unparse(a) for a in call['_rba.start'].args], ['self._cont', 'self.m', 'self.root', 'self.slot', 'self.dock_inhand', 'self.pick.candidate', '(kp, kd)', 'lim'])
        self.assertIn("insert_mode and os.environ.get('TRIM_RUN_B') == '1'", behind(call['_rba.start']))
        marks = [n for n in ast.walk(tree) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'self._run_b']
        self.assertEqual(len(marks), 1); self.assertIn("insert_mode and os.environ.get('TRIM_RUN_B') == '1'", behind(marks[0]))
        for name in ('further_picture', 'wrist_feed', 'placing_started', 'live.note_fingers', 'live.new_events'):
            self.assertIn("getattr(self, '_run_b', False)", behind(call[name]), name)

    def test_packet_of_the_policy(self):
        """Requests and events go to the engine once; without run B the packet is the one of before."""
        from . import policy
        send = next(c for c in vars(policy).values() if isinstance(c, type) and '_carry_out' in vars(c))._carry_out
        out = ('cmd', 'phase', 0., '', None); carry = NS(dock_pending=None); self.assertIs(send(NS(carry=carry), out), out)
        carry.wrist_out = True; self.assertEqual(send(NS(carry=carry), out)[4], dict(wrist_request=True)); self.assertIs(carry.wrist_out, False)      # as before run B
        carry.dock_pending = 'estimate'; self.assertEqual(send(NS(carry=carry), out)[4], dict(dock_in_hand='estimate')); self.assertIsNone(carry.dock_pending)
        carry.wrist_out, carry.run_b_out = 3, ['stage1']; self.assertEqual(send(NS(carry=carry), out)[4], dict(wrist_request=3, run_b_events=['stage1'])); self.assertIs(send(NS(carry=carry), out), out)

    def test_pictures_are_kept_as_the_fit_got_them(self):
        """Every wrist picture, also of a refused fit: same arrays and time as at the fit, and a later change of the buffer does not reach the copy. Keeping never raises."""
        from . import wrist_fit_bg as WB
        got, shots = [], []

        class Job:
            def __init__(self, fit, budget): self.result = dict(ok=len(got) != 1, reason='planted', T_wrist_part=pose(3), compute_s=.1, used_mm=(1., 35.), used_deg=(.1, 6.))
            def start(self, depth, joints, *a): got.append((depth.copy(), joints.copy(), a[-1])); depth[:] = 0.; joints[:] = 0.                      # the worst case: the fit writes into its inputs
        with mock.patch.object(WB, 'WalkEndJob', Job), mock.patch.object(WB, 'WaitingPointJob', Job):
            dock, wrist = RA.wrist_parts('fit', [], shots); image = lambda k: np.full((4, 6), k, np.float32)
            dock(image(1), np.arange(43.), 30.5)
            with self.assertRaises(RW.WristRefusal): wrist(image(2), np.arange(43.) + 1, pose(3), 49.4)
            wrist(image(3), np.arange(43.) + 2, pose(3), 50.9)
            self.assertEqual([(x['picture'], x['t_picture']) for x in shots], [('first', 30.5), ('later', 49.4), ('later', 50.9)])
            for x, (d, j, t) in zip(shots, got):
                self.assertTrue(np.array_equal(x['depth'], d) and np.array_equal(x['joints'], j) and x['t_picture'] == t and x['sha256'] == RW.picture_checksum(d, j))
            self.assertEqual(len({x['sha256'] for x in shots}), 3)
            with self.assertRaises(Exception): wrist(None, np.arange(43.), pose(3), 60.)                     # no picture: the refusal comes from the fit, not from the keeping
        self.assertIn('not kept: AttributeError', shots[-1]['error']); self.assertNotIn('depth', shots[-1])
        d, j = image(1), np.arange(43.); c = RW.picture_checksum(d, j); e = j.copy(); e[5] += 1e-12
        self.assertEqual(len({c, RW.picture_checksum(d, e), RW.picture_checksum(d.T, j), RW.picture_checksum(d.astype(float), j)}), 4)      # one angle, shape, type: another checksum


if __name__ == '__main__':
    unittest.main()
