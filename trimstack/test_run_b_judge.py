"""Evaluation of a run B on made-up records: one good run and one planted fault per criterion. Kinematics only, the robot stands away from the racks and
the "full depth" is where the part of the made-up run ends. Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_judge"""
import contextlib
import hashlib
import io
import json
import os
import tempfile
import unittest
from unittest import mock

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as Rot

from . import run_b_judge as J
from . import slot_plan as SP

ROOT = os.environ.get('TRIM_ROOT')
M = mj.MjModel.from_xml_path(os.path.join(ROOT, 'g1_free.xml')) if ROOT else None


def part_points():
    b = M.body('part_S15').id; out = []
    for g in range(M.ngeom):
        if M.geom_bodyid[g] == b and M.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
            k = M.geom_dataid[g]; out.append(M.mesh_vert[M.mesh_vertadr[k]:M.mesh_vertadr[k] + M.mesh_vertnum[k]] @ Rot.from_quat(M.geom_quat[g][[1, 2, 3, 0]]).as_matrix().T + M.geom_pos[g])
    return np.vstack(out)


LEG1_AT = 2.                    # start of leg 1 in the made-up record


@unittest.skipIf(M is None, 'TRIM_ROOT unset')
class Judge(unittest.TestCase):
    ADR = None if M is None else [M.joint(n).qposadr[0] for n in J.PATH]
    HOLD = np.array([-.3, -.3, 0., .6, 0., 0., 0., 0.])

    def record(self, folder, fault='', order='D01'):
        d, w, p = mj.MjData(M), M.body('right_wrist_yaw_link').id, M.body('part_S15').id; pa, free = M.jnt_qposadr[M.body_jntadr[p]], M.jnt_qposadr[M.body_jntadr[M.body('pelvis').id]]
        ts = np.arange(41) / 10.; rel, R0 = np.array([0.2972, 0.09, -0.0954]), Rot.from_rotvec([-1.228, 0.275, 0.566]).as_matrix(); q0 = M.qpos0.copy(); q0[free:free + 3] = [-1.6, 0., .79]
        t_rows = np.arange(0., 1.001, .01); q_rows = self.HOLD + np.outer(3 * t_rows ** 2 - 2 * t_rows ** 3, np.full(8, .05)); out = []
        d.qpos[:] = q0; mj.mj_kinematics(M, d); foot0 = d.xpos[M.body('left_ankle_roll_link').id].copy()
        for t in ts:
            q = q0.copy(); q[self.ADR] = [np.interp(t - 1., t_rows, c) for c in q_rows.T]; late = t > 2.5
            if fault == 'arm lags' and t > 1.: q[self.ADR[3]] += .03
            if fault.startswith('left hand at the part') and late: q[[M.joint('left_%s_joint' % n).qposadr[0] for n in ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow')]] = float(fault.split()[-1]) * np.array([-.43829, -.17884, -.51694, .64275])      # factor 1: 9 mm
            if fault.startswith('wrist pitch ') and late: q[self.ADR[5]] = float(fault.split()[-1])
            if fault == 'body moves' and late: q[free + 1] += .004
            if fault == 'body turns' and late: q[free + 3:free + 7] = Rot.from_euler('z', .6, degrees=True).as_quat()[[3, 0, 1, 2]]
            d.qpos[:] = q; mj.mj_kinematics(M, d); H, r = d.xmat[w].reshape(3, 3), rel.copy()
            if fault == 'part slips' and t > 1.: r[0] += .004 * (t - 1.)
            if fault == 'part short' and t > 3.4: r[0] -= .012
            if fault == 'part short for a moment' and 3.4 < t < 3.6: r[0] -= .012
            if fault == 'part leaves the hand': r[1] += .5 * late
            room = dict(sideways=[0, .004, 0], sinks=[0, 0, -.004]).get(fault.replace('part ', ''), [0, 0, 0]); q[pa:pa + 3] = d.xpos[w] + H @ r + np.array(room) * max(t - 1., 0.); q[pa + 3:pa + 7] = Rot.from_matrix(H @ R0).as_quat()[[3, 0, 1, 2]]
            if fault == 'part turns about a corner' and t > 1.:                                               # 1 deg/s about the first outer point: this point stays, the far end moves
                P = part_points(); c = P[ConvexHull(P).vertices[0]]; X = H @ R0; Y = X @ Rot.from_euler('y', t - 1., degrees=True).as_matrix(); q[pa:pa + 3] += (X - Y) @ c; q[pa + 3:pa + 7] = Rot.from_matrix(Y).as_quat()[[3, 0, 1, 2]]
            if fault.startswith('in the hand '):                                                              # true pose since 0.5 s: turned about the grip line, about another axis through it, or shifted; back again when leg 1 starts
                from .run_b_assembly import TURN_AXIS, TURN_POINT_M as g, turned
                X0 = np.eye(4); X0[:3, :3], X0[:3, 3] = R0, rel; kind, size = fault[12:].split(' by '); size = float(size.split(',')[0]) if .5 <= t < LEG1_AT else 0.
                if kind == 'turned': X0 = turned(X0, size)
                if kind == 'shifted': X0[:3, 3] += 1e-3 * size * np.array([0., 0., 1.])
                if kind == 'tilted': Z = Rot.from_rotvec(np.radians(size) * np.cross(TURN_AXIS, [1., 0., 0.]) / np.linalg.norm(np.cross(TURN_AXIS, [1., 0., 0.]))).as_matrix(); X0[:3, :3], X0[:3, 3] = Z @ R0, g + Z @ (rel - g)
                q[pa:pa + 3] = d.xpos[w] + H @ X0[:3, 3]; q[pa + 3:pa + 7] = Rot.from_matrix(H @ X0[:3, :3]).as_quat()[[3, 0, 1, 2]]
            if fault == 'left foot moves':                                                                    # .2 deg/s about the vertical and 1 mm/s sideways, given to the whole robot and part; the right foot gets it, too
                turn = Rot.from_euler('z', .2 * t, degrees=True); c = foot0
                for a in (free, pa): q[a:a + 3] = turn.apply(q[a:a + 3] - c) + c + [0., .001 * t, 0.]; q[a + 3:a + 7] = (turn * Rot.from_quat(q[a + 3:a + 7][[1, 2, 3, 0]])).as_quat()[[3, 0, 1, 2]]
            if fault == 'part at the rack' and late: q[pa:pa + 3] = d.geom_xpos[next(g for g in range(M.ngeom) if M.body(M.geom_bodyid[g]).name == 'target_cart' and M.geom_contype[g])]
            if fault.startswith('part in slot ') and late:                                                   # put there by hand: level, front at 462 mm, 20 mm above the shelf, in the middle
                y = dict(D01=-.2475, D02=-.3885)[fault[13:16] if t < 3.5 else fault[-3:]]; V = part_points() @ SP.R_LEVEL.T; q[pa:pa + 3] = [.462 - V[:, 0].max(), y - (V[:, 1].max() + V[:, 1].min()) / 2, 1.05 - V[:, 2].min()]
                q[pa + 3:pa + 7] = Rot.from_matrix(SP.R_LEVEL).as_quat()[[3, 0, 1, 2]]
            if fault == 'another part in the hand' and late: o = M.jnt_qposadr[M.body_jntadr[M.body('part_S16').id]]; q[o:o + 7] = q[pa:pa + 7]
            if fault == 'finger at another part' and late:                                                    # one corner of the other part at a finger, the own part away from both
                o = M.jnt_qposadr[M.body_jntadr[M.body('part_S16').id]]; q[o:o + 7] = np.r_[d.xpos[M.body('right_hand_index_1_link').id] - part_points()[0], 1., 0., 0., 0.]; q[pa + 1] += 3.
            out.append(q)
        d.qpos[:] = out[-1]; mj.mj_kinematics(M, d); W = np.eye(4); W[:3, :3], W[:3, 3] = R0, rel
        live = dict(state='done', end_kind=None, errors=[], rest_fits=[] if fault == 'no times of the head pictures' else [[0., .03]], takeover_law=None if fault == 'no time of the take-over law' else [0., .5, .6 if fault == 'take-over law too long' else .2], processors=[0, 1], late='refuse', waits=dict(picture_after_s=1., stop_picture_after_s=.5), fingers=None, takeover_late='wall 0.8 s' if fault == 'leg law late' else '', events=[[0., 'rest'], [1., 'stage1'], [2., 'done']], played=[dict(seg='stage1', t0=1., t=t_rows.tolist(), q=q_rows.tolist())] + [dict(seg=n, t0=a, t=[0., b], q=[q_rows[-1].tolist()] * 2) for n, a, b in (('leg1', 2., .4), ('leg2', 2.5, .5))],
                    estimates=[dict(leg=1, t_picture=1., t=1.5, W=W.tolist()), dict(leg=2, t_picture=4., t=4., W=W.tolist())],      # the second one at the end, so that the drift after the first is seen for 3 s
                    numpy_huge_pages=False, nice=5, jobs=[dict(name=n, t_start=20. * k, wall_s=1., slot_s=8., late=fault == 'late', load=30. + k, free_gb=40. - k) for k, n in enumerate(J.JOBS)], row_check=dict(part_wall=23.11, part_shelf=29.68, part_other_rack=19.43), rest_at_stop=None)
        live['jobs'][0]['t_start'] = 0.; live['first_estimate'] = W.tolist(); live['stage1_start'] = dict(t=1., rest=dict(ok=True, wrist_mm_s=[.1, .2], gyro_deg_s=.01), wrist_estimate_age_s=1., base_shift=[1e-4] * 3 + [0.] * 3)
        if fault == 'first estimate 10 mm wrong': live['first_estimate'][2][3] += .01
        if 'header 14 mm' in fault: live['row_check']['part_other_rack'] = 14.
        if 'shelf 8 mm' in fault: live['row_check']['part_shelf'] = 8.
        if fault == 'no row check': live['row_check'] = None
        if fault == 'row check without the header': del live['row_check']['part_other_rack']
        if fault == 'error at the first picture': live['errors'] = [[1.5, 'IndexError: x']]
        if fault == 'errors not recorded': del live['errors']
        if fault == 'computing time missing': live['jobs'][3]['wall_s'] = None
        if fault == 'computing time is no number': live['jobs'][3]['wall_s'] = float('nan')
        if fault == 'time of a head picture is no number': live['rest_fits'] = [[0., float('inf')]]
        if fault == 'no first estimate': live['first_estimate'] = None
        if fault == 'time of the first picture not recorded': del live['jobs'][0]['t_start']
        audit = dict(stop='run B: end of leg 2 reached', carry=dict(faults=dict(part_rack=0, robot_rack=0, left_arm=0), lost_part=fault == 'lost', fall=fault == 'fall'))
        audit.update(solver_warnings=0, neighbor_drift_mm=.1); audit['carry']['ticks'] = 40
        if fault == 'solver warning': audit['solver_warnings'] = 1
        if fault == 'solver warnings not recorded': del audit['solver_warnings']
        if fault == 'contacts not counted': audit['carry']['ticks'] = 0
        if fault == 'number of contact steps not recorded': del audit['carry']['ticks']
        if fault.startswith('without rows of '): live['played'] = [dict(x, t=[], q=[]) if x['seg'] == fault[16:] else x for x in live['played']]
        if fault.startswith('without estimate '): live['estimates'] = [e for e in live['estimates'] if e['leg'] != int(fault[-1])]
        if fault.startswith('without calculation '): live['jobs'] = [j for j in live['jobs'] if j['name'] != fault[20:]]
        if fault == 'over its slot, not marked': live['jobs'][3]['wall_s'] = 8.01
        if fault == 'together over the slot':
            for j in [j for j in live['jobs'] if j['name'] != J.REST_JOB][1:4]: j.update(t_start=20., wall_s=3.)      # each one inside its 8 s
        if fault == 'no computing time': live['jobs'][3]['wall_s'] = None
        if fault == 'touch': audit['carry']['faults']['robot_rack'] = 1
        if fault == 'refused at once': live.update(state='refused', events=[[0., 'refused']], played=[], estimates=[]); audit['stop'] = 'FAILED: run B refused by name: x'
        if fault == 'no record': live = dict(error='record not written: x')
        if fault == 'mark': live['late'] = 'mark'
        if fault == 'refused': live['state'], audit['stop'] = 'refused', 'run B stopped by name in the slot, part held, NOT placed (at the 0.20 m stop): x'
        if fault == 'driver error': live['state'], audit['stop'] = 'refused', 'FAILED: run B refused by name: driver error in state entry: x'
        if fault == 'no end': audit['stop'] = 'Trial timeout'
        if fault == 'placing path': audit['stop'] = 'FAILED: run B stopped: the placing path of the carry has started (x) at 50.000 s'
        if fault == 'text of a refusal': audit['stop'] = 'FAILED: run B refused by name: x'
        if fault == 'state refused, text done': live['state'] = 'refused'
        if fault in ('error without a type', 'alarm of the guard'): live['state'], audit['stop'] = 'refused', 'FAILED: run B refused by name: stage 1: rows invalid'
        if fault.startswith('error: '): live['state'], audit['stop'] = 'refused', 'FAILED: run B refused by name: ' + fault[7:]
        if fault == 'picture 10 mm wrong': live['estimates'][0]['W'] = (np.array(live['estimates'][0]['W']) + 1e-2 * np.outer(np.r_[H.T @ [0, 1, 0], 0], [0, 0, 0, 1])).tolist()
        if fault == 'short standstill': live['played'][-1]['t0'] = 2.7                                # leg 2 ends 0.8 s before the end of the record
        if live.get('state') == 'refused': live['end_kind'] = 'error' if fault == 'error without a type' else 'alarm' if fault == 'alarm of the guard' else 'rule'
        if fault == 'kind of the end not recorded': del live['end_kind']
        if fault == 'rule and done': live['end_kind'] = 'rule'
        for name, x in (('config.json', dict(transfer=order)), ('audit.json', audit), ('insert_log.json', {} if fault == 'other run' else dict(run_b=live))):
            with open(os.path.join(folder, name), 'w') as f:
                json.dump(x, f)
        old = dict(ok=False, T_wrist_part=None, reason='ambiguous consistent clusters' if fault == 'older estimate refused' else 'not computed: run B has its own estimate')
        if fault == 'older estimate used, text of a refusal': old = dict(ok=True, T_wrist_part=W.tolist(), reason='not computed: x')
        if fault == 'older estimate used': old = dict(ok=True, T_wrist_part=W.tolist(), reason='accepted')
        if fault != 'no older record':
            with open(os.path.join(folder, 'inhand_dock.json'), 'w') as f:
                json.dump(dict(k=1, t=0., in_hand=old, err=None), f)
        out, ts = np.array(out), ts.copy(); keep = np.ones(len(ts), bool)
        if fault == 'a row is missing': keep[23] = False
        if fault == 'the first rows are missing': keep[:3] = False
        if fault == 'a row without its time': ts[23] = np.nan
        np.savez(os.path.join(folder, 'trajectory.npz'), qpos=out[keep], time=ts[keep])

    def judge(self, fault='', order='D01'):
        with tempfile.TemporaryDirectory() as folder:
            self.record(folder, fault, order); return J.judge(folder)

    @classmethod
    def setUpClass(cls):
        """Good run: "full depth" is where its part ends, and the place in the slot is taken as good (it has tests of its own)."""
        cls.enterClassContext(mock.patch.object(J, 'ROW_GAP_S', .1001))                       # the made-up record has ten rows per second
        with mock.patch.object(J, 'FULL', 9.): cls.full = cls().judge()['front_depth_end_mm'] / 1e3
        cls.good = cls().at_the_end()

    def at_the_end(self, fault=''):
        with mock.patch.object(J, 'FULL', self.full), mock.patch.object(J, 'slot_walls', return_value=dict(open=None)), mock.patch.object(J, 'place', return_value=dict(open=9.)):
            return self.judge(fault)

    def breaks(self, number, *faults):
        """Each planted fault breaks this criterion, and with it the whole run."""
        for fault in faults:
            with self.subTest(fault):
                r = self.at_the_end(fault); self.assertIn(number, [int(k.split()[0]) for k, v in r['criteria'].items() if not v]); self.assertFalse(r['all'])

    def test_good_run(self):
        self.assertTrue(self.good['all'], self.good); self.assertEqual([int(k.split()[0]) for k in self.good['criteria']], list(range(1, 11)))
        self.assertLess(self.good['pictures'][0]['error_of_the_estimate_mm'], .01); self.assertLess(self.good['follow_mm'], .01)
        n = len(J.JOBS) - 1; self.assertEqual(self.good['computer'], dict(largest_load=30. + n, least_free_gb=40. - n, numpy_huge_pages=False, nice=5))

    def test_1_end(self):
        self.breaks(1, 'error without a type', 'alarm of the guard', 'kind of the end not recorded', 'rule and done', 'error at the first picture', 'errors not recorded'); self.breaks(1, 'driver error', 'no end', 'placing path', 'text of a refusal', 'state refused, text done', 'error: path law: ValueError: x', 'error: arm feedforward: ZeroDivisionError: x', 'error: guard error: KeyError: x', 'error: something new: IndexError: x')
        for text in ('late: computing time 1.200 s, slot 1.000 s', 'correct: correction refused: PathRefusal: grasp_contact', 'W refused: part covered by something else'):      # refusals by a rule are a named end
            self.assertTrue(self.at_the_end('error: ' + text)['criteria']['1 named end that fits the state, no error of the program'], text)

    def test_missing_evidence_does_not_pass(self):
        """A run that ends with 'done' has rows of all three parts of the path, both later estimates and every calculation in its record; each one is needed."""
        self.assertEqual(self.good['missing_in_the_record'], [])
        self.breaks(1, *['without rows of ' + n for n in J.SEGMENTS], 'without estimate 1', 'without estimate 2', *['without calculation ' + n for n in J.JOBS])
        self.assertEqual(self.at_the_end('without calculation nominal plan')['missing_in_the_record'], ['nominal plan'])
        self.assertEqual(self.at_the_end('refused at once')['missing_in_the_record'], [])                     # a refusal ends the chain early, its record is shorter

    def test_2_contact(self): self.breaks(2, 'touch', 'lost', 'fall', 'solver warning', 'solver warnings not recorded', 'contacts not counted', 'number of contact steps not recorded')
    def test_3_distance(self):
        self.breaks(3, 'part at the rack', 'another part in the hand', 'finger at another part')
        r = self.at_the_end('finger at another part'); self.assertGreater(r['part_rack']['least_mm'], 79.); self.assertLess(r['hand_rack']['least_mm'], 5.); self.assertEqual(r['hand_rack']['pair'][1], 'part_S16')
    def test_4_following(self): self.breaks(4, 'arm lags')
    def test_5_drift(self): self.breaks(5, 'part slips', 'part leaves the hand', 'part sideways', 'part sinks', 'part turns about a corner', 'refused at once')
    def test_6_body(self): self.breaks(6, 'body moves', 'body turns')
    def test_7_depth(self): self.breaks(7, 'part short', 'part short for a moment', 'refused at once', 'refused', 'short standstill', 'without rows of leg2')
    def test_8_computing_time(self): self.breaks(8, 'late', 'leg law late', 'mark', 'take-over law too long', 'no time of the take-over law', 'no times of the head pictures', 'together over the slot', 'over its slot, not marked', 'no computing time', 'computing time missing', 'computing time is no number', 'time of a head picture is no number')
    def test_10_range_of_stage_1(self):
        """Turn since the first picture, shift of the grip point, farthest point from the nearest checked pose: each limit alone, just inside and just outside; the contact criteria stay good."""
        self.breaks(10, 'in the hand turned by 6.5', 'in the hand shifted by 5.5', 'in the hand tilted by 2.5', 'first estimate 10 mm wrong', 'no first estimate', 'time of the first picture not recorded', 'without rows of stage1', 'without calculation dock wrist estimate')
        v = self.good['range_in_stage1']['value']; self.assertLess(max(v.values()), .01); self.assertEqual(self.good['range_in_stage1']['age_at_the_start_s'], 1.)
        for fault, turn, shift, far, ok in (('turned by 5.8', 5.8, 0., .1, True), ('turned by 6.5', 6.5, 0., None, False), ('shifted by 4.8', 0., 4.8, 4.8, True), ('shifted by 5.5', 0., 5.5, 5.5, False), ('turned by -1', 1., 0., None, True), ('tilted by 2.5', 2.5, 0., None, False)):
            with self.subTest(fault):
                r = self.at_the_end('in the hand ' + fault); v = r['range_in_stage1']['value']; self.assertAlmostEqual(v['turn_deg'], turn, delta=.01); self.assertAlmostEqual(v['grip_shift_mm'], shift, delta=.01)
                if far is not None: self.assertAlmostEqual(v['farthest_point_mm'], far, delta=.16)
                self.assertEqual(r['criteria']['10 part inside the range that was checked for stage 1'], ok, v); self.assertTrue(all(x for k, x in r['criteria'].items() if k[:2] in ('2 ', '3 ')))
                if fault == 'tilted by 2.5': self.assertGreater(v['farthest_point_mm'], J.RANGE['farthest_point_mm'])
        for fault, limit in (('shifted by 4.8, header 14 mm', 4.), ('shifted by 4.8, shelf 8 mm', 3.), ('shifted by 3.5, header 14 mm', 4.), ('shifted by 4.8', 9.3)):      # the stand of this run leaves less than that of dry run A
            r = self.at_the_end('in the hand ' + fault); self.assertAlmostEqual(r['range_in_stage1']['limit']['farthest_point_mm'], limit, delta=1e-6); self.assertEqual(r['criteria']['10 part inside the range that was checked for stage 1'], r['range_in_stage1']['value']['farthest_point_mm'] <= limit, fault)
        self.breaks(10, 'no row check', 'row check without the header')
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()) as out:
            self.record(folder, 'in the hand turned by 6.5'); self.assertEqual(J.main(['x', folder, os.path.join(folder, 'out.json')]), 1)
        self.assertRegex(out.getvalue(), 'ALL False +NOT PASSED: part outside the range that was checked'); self.assertIn('stand moved since the plan by [0.1, 0.1, 0.1] mm', out.getvalue())

    def test_walk_of_the_reference_run(self):
        rng = np.random.default_rng(1); s, c, q = rng.normal(size=(3001, 94)), rng.normal(size=(3001, 43)), rng.normal(size=(76, 9)); q[:, 3:7] = [1., 0., 0., 0.]
        def write(folder, name, s, c, q, t=None):
            p = os.path.join(folder, name); os.mkdir(p); np.savez(p + '/bus.npz', sensors=s, ctrl=c, dt=.001); np.savez(p + '/trajectory.npz', time=np.arange(len(q)) * .04 if t is None else t, qpos=q); return p
        with tempfile.TemporaryDirectory() as folder:
            ref = write(folder, 'ref', s, c, q); late = [x.copy() for x in (s, c, q)]; late[0][2001:] += 1.; late[1][2001:] += 1.; late[2][51:] += 1.
            r = J.same_walk(write(folder, 'later', *late), ref, 2.); self.assertTrue(r['identical'], r); self.assertEqual(r['rows'], dict(sensors=2001, ctrl=2001, qpos=51))      # only what comes after the first calculation may differ
            for n, (k, i, at) in enumerate(((0, 2000, 2.), (1, 1500, 1.5), (2, 50, 2.), (2, 0, 0.))):
                x = [y.copy() for y in (s, c, q)]; x[k][i, 0] = np.nextafter(x[k][i, 0], 9.); r = J.same_walk(write(folder, 'x%d' % n, *x), ref, 2.); self.assertFalse(r['identical']); self.assertAlmostEqual(r['first_difference_s'], at)
            x = q.copy(); x[:, 0] += .003; r = J.same_walk(write(folder, 'moved', s, c, x), ref, 2.); self.assertEqual((r['identical'], r['pelvis_difference_mm'], r['first_difference_s']), (False, [3., 0., 0.], 0.))
            self.assertFalse(J.same_walk(write(folder, 'short', s[:1500], c[:1500], q), ref, 2.)['identical']); self.assertFalse(J.same_walk(ref, write(folder, 'short2', s, c, q[:30]), 2.)['identical'])
            with contextlib.redirect_stdout(io.StringIO()) as out:
                os.mkdir(folder + '/run'); self.record(folder + '/run', ''); J.main(['x', folder + '/run', folder + '/a.json']); self.assertIn('walk against the reference run: NOT COMPARED', out.getvalue()); self.assertIn('needs about 4 ms per 1 ms of simulated time; the simulated clock waits for it', out.getvalue())

    def test_9_older_estimate(self): self.breaks(9, 'older estimate refused', 'older estimate used', 'older estimate used, text of a refusal', 'no older record')

    def test_wrong_picture(self):
        """An estimate that is 10 mm wrong: the drift alone does not show it, the allowance of the planner does."""
        x, y = self.at_the_end('picture 10 mm wrong')['pictures'][0], self.good['pictures'][0]; self.assertAlmostEqual(x['error_of_the_estimate_mm'], 10., delta=.05)
        self.assertAlmostEqual(x['planner_allowance_exceeded_mm'], 8., delta=.1); self.assertLess(x['drift_above_budget_mm'], 0.01); self.assertLess(y['planner_allowance_exceeded_mm'], 0.01)

    def test_beside_the_rack(self):
        """Real slot, the part of the made-up run ends far beside the rack, everything else is good."""
        with mock.patch.object(J, 'FULL', self.full): r = self.judge()
        self.assertEqual([k.split()[0] for k, v in r['criteria'].items() if not v], ['7']); self.assertLess(min(r['place_mm'].values()), -500.)

    def test_force_of_the_digits_is_reported(self):
        """Always printed, also when the record is missing; no limit."""
        force = dict(index=dict(largest_sum_n=132.88, net_then_n=3.3, t_s=4.18), thumb=dict(largest_sum_n=0., net_then_n=0., t_s=None))
        for given, text in ((force, 'index 132.9 N, net 3.3 N, at 4.18 s; thumb 0.0 N'), (None, 'NO RECORD')):
            with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()) as out:
                self.record(folder); p = os.path.join(folder, 'audit.json')
                with open(p) as f: a = json.load(f)
                if given: a['carry']['digit_force'] = given
                with open(p, 'w') as f: json.dump(a, f)
                J.main(['x', folder, os.path.join(folder, 'out.json')])
                with open(os.path.join(folder, 'out.json')) as f: r = json.load(f)
            self.assertEqual(r['digit_force'], given); self.assertIn('largest force of each digit on the part (reported, no limit', out.getvalue()); self.assertIn(text, out.getvalue()); self.assertEqual(len(r['criteria']), 10)

    # Recorded waiting posture of walk 23 (reference of own_links_v2.py: 6.16 mm from the wrist to the own shoulder, on the surface), joints of J.PATH
    NEAR_SHOULDER = np.array([-.04835, -1.60256, -1.35873, -.73357, .1041, -1.32042, .8671, -.89283])

    def test_own_links_on_the_real_surface(self):
        """Wrist at the own shoulder: the collision shapes keep the 5 mm, the visible surface does not. Criterion 3 must fail then. A part that is not at the hand cannot be judged and does not pass."""
        with open(os.path.join(os.path.dirname(J.__file__), 'own_links_v2.py'), 'rb') as f: self.assertEqual(hashlib.sha256(f.read()).hexdigest(), 'abc22142d71210ecb2ebbc59c135ffb74eea67df0f6cfbf0c27796177edad49e')      # the reviewed file, unchanged
        name = '3 real distances (racks, other parts, own links)'; bend = np.eye(8)[3]
        for turn, least, ok in ((0., 6.16, False), (.1, None, True), (-.02, 3.85, False)):      # the made-up run starts .05 rad before this posture in every joint: .63 mm with turn 0
            self.HOLD = self.NEAR_SHOULDER - .05 + turn * bend; r = self.judge(); x = r['own_surface']['leg2']; self.assertGreater(r['own']['least_mm'], 5.); self.assertEqual(r['criteria'][name], ok)
            if least: self.assertAlmostEqual(x['least_mm'], least, delta=.03); self.assertEqual((x['pair'], x['kind']), (['right_wrist_yaw_link', 'right_shoulder_roll_link'], 'surface'))
        del self.HOLD; r = self.judge(); self.assertTrue(r['criteria'][name]); self.assertEqual(list(r['own_surface']), ['before stage 1', 'stage1', 'leg1', 'leg2'])
        with self.assertRaisesRegex(ValueError, 'times that are not finite'): self.judge('a row without its time')
        for fault in ('a row is missing', 'the first rows are missing'): r = self.judge(fault); self.assertFalse(r['criteria'][name], fault); self.assertGreater(r['largest_step_of_the_record_s'], .19)
        for fault, rule, least, limit, ok in (('left hand at the part 1.0', 'own_surface_part', 9., 10., False), ('left hand at the part .99', 'own_surface_part', None, 10., True),
                                              ('wrist pitch -1.565', 'own_surface_wrist_pairs', None, 1., False), ('wrist pitch -1.5', 'own_surface_wrist_pairs', None, 1., True)):      # the rule alone breaks the criterion: everything else keeps its own limit
            with self.subTest(fault):
                r = self.judge(fault); x = r[rule]['leg2']; others = [y['least_mm'] >= n for k, n in J.OWN_SURFACE_MM.items() if k != rule for y in r[k].values()] + [r[k]['least_mm'] >= n for k, n in J.LIM.items()]
                self.assertTrue(all(others), r); self.assertEqual((x['least_mm'] >= limit, r['criteria'][name], x['limit_mm']), (ok, ok, limit), x); self.assertGreater(x['least_mm'], 0.); self.assertLess(x['least_mm'], 12.)
                if least: self.assertAlmostEqual(x['least_mm'], least, delta=.05)
        r = self.judge('part leaves the hand'); self.assertFalse(r['criteria'][name]); self.assertIn('NOT JUDGED', r['own_surface']['leg2']['pair'][0])

    def test_feet_are_reported(self):
        """The whole robot turns .2 deg/s about the left ankle and moves 1 mm/s sideways for 4 s: .8 deg and 4 mm at the left foot, more slip at the right one. Good run: zero."""
        r = self.judge('left foot moves'); x, y = r['feet']['left'], r['feet']['right']
        for v in (x, y): self.assertAlmostEqual(v['yaw_end_deg'], .8, places=3); self.assertAlmostEqual(v['yaw_deg_per_s'], .2, places=4); self.assertAlmostEqual(v['turn_max_deg'], .8, places=3); self.assertEqual(v['seconds'], 4.)
        self.assertTrue(np.allclose(x['slip_end_mm'], (0., 4.), atol=1e-3)); self.assertAlmostEqual(x['slip_mm_per_s'], 1., places=3)
        lever = 1e3 * np.linalg.norm(np.array(y['slip_end_mm']) - x['slip_end_mm']) / np.radians(.8) / 1e6; self.assertTrue(.1 < lever < .5, lever)      # distance of the feet in m
        self.assertEqual({k: v for k, v in self.good['feet']['left'].items() if k != 'seconds'}, dict(yaw_end_deg=0., turn_end_deg=0., turn_max_deg=0., yaw_deg_per_s=0., slip_end_mm=[0., 0.], slip_max_mm=0., slip_mm_per_s=0.))

    def test_saved_pictures_are_those_of_the_fit(self):
        """Unchanged picture, changed picture, picture without a file, estimate without its picture."""
        from .run_b_live import RunBLive
        from .run_b_wrist import keep_picture
        shots = []; [keep_picture(shots, 'later', np.full((3, 4), k, np.float32), np.arange(43.) + k, t) for k, t in ((1, 1.), (2, 4.))]
        with tempfile.TemporaryDirectory() as folder:
            self.record(folder); p = os.path.join(folder, 'insert_log.json')
            with open(p) as f: log = json.load(f)
            self.assertEqual((self.good['wrist_pictures'], self.good['estimates_without_their_picture']), ([], ['first', 1., 4.]))              # nothing saved: said, not hidden
            log['run_b']['first_estimate'] = None; live = mock.Mock(shots=shots); self.assertEqual(RunBLive.save_pictures(live, folder), 2)
            log['run_b']['wrist_pictures'] = [{k: v for k, v in x.items() if k not in ('depth', 'joints')} for x in shots] + [dict(picture='later', t_picture=5., error='not kept')]
            with open(p, 'w') as f: json.dump(log, f)
            r = J.judge(folder); self.assertEqual([x['same_as_at_the_fit'] for x in r['wrist_pictures']], [True, True, False]); self.assertEqual(r['estimates_without_their_picture'], [])
            shots[0]['joints'][7] += 1e-9; RunBLive.save_pictures(live, folder)                                                    # one joint angle of the file changed
            r = J.judge(folder); self.assertEqual([x['same_as_at_the_fit'] for x in r['wrist_pictures']], [False, True, False]); self.assertEqual(r['estimates_without_their_picture'], [1.]); self.assertEqual(r['picture_file'], 'readable')
            p2 = os.path.join(folder, 'run_b_pictures.npz')                                                                        # cut off by a full disk: said, and the evaluation goes on
            with open(p2, 'rb') as f: whole = f.read()
            with open(p2, 'wb') as f: f.write(whole[:len(whole) * 6 // 10])
            r = J.judge(folder); self.assertIn('NOT READABLE: BadZipFile', r['picture_file']); self.assertEqual(r['estimates_without_their_picture'], [1., 4.]); self.assertEqual(len(r['criteria']), 10)
            log['run_b']['first_estimate'] = np.eye(4).tolist()                                                                    # the first estimate has no time in the record; its picture is found by its name
            with open(p, 'w') as f: json.dump(log, f)
            self.assertEqual(J.judge(folder)['estimates_without_their_picture'], ['first', 1., 4.])
            os.remove(p2); self.assertIn('NOT READABLE: FileNotFoundError', J.judge(folder)['picture_file'])

    def test_not_a_run_b(self):
        for fault, text in (('other run', 'not a run with TRIM_RUN_B=1'), ('no record', 'record not written')):
            with self.assertRaisesRegex(ValueError, text): self.judge(fault)

    def test_walls_of_the_ordered_slot(self):
        """By name, for the first, a middle and the last slot of the row; the free width is that of the scene description."""
        d = mj.MjData(M); mj.mj_kinematics(M, d); y = {}
        for slot, left, right in (('D01', 'target_cheek0_1', 'target_divider_D01'), ('D02', 'target_divider_D01', 'target_divider_D02'), ('D06', 'target_divider_D05', 'target_cheek0_-1')):
            w = J.slot_walls(M, d, slot); self.assertEqual(set(w), {left, right, 'target_row1_shelf', 'target_header', 'target_back', 'target_row1_shelf (front edge)'})
            self.assertAlmostEqual(w[left][2] - w[right][2], .135, places=6); self.assertAlmostEqual(w['target_row1_shelf'][2], 1.03, places=6); self.assertAlmostEqual(w['target_row1_shelf (front edge)'][2], 0., places=6); y[slot] = (w[left][2] + w[right][2]) / 2
        self.assertTrue(np.allclose([y['D01'], y['D02'], y['D06']], (-.2475, -.3885, -.9525)))
        inside = np.array([[.1, -.25, 1.1], [.4, -.24, 1.2]]); w = J.slot_walls(M, d, 'D01'); self.assertGreater(min(J.place(inside, w).values()), 0.)
        for shift, wall in (([0, .08, 0], 'target_cheek0_1'), ([0, -.08, 0], 'target_divider_D01'), ([0, 0, -.08], 'target_row1_shelf'), ([0, 0, .12], 'target_header'), ([.5, 0, 0], 'target_back'), ([-.11, 0, 0], 'target_row1_shelf (front edge)')):
            self.assertEqual([k for k, v in J.place(inside + np.array(shift), w).items() if v < 0], [wall])      # one point behind one wall is enough

    def test_part_in_the_neighbouring_slot(self):
        """The part ends level, at full depth and without touching anything, once in D01 and once in D02: only the ordered slot counts."""
        for order, end, good in (('D01', 'D01', True), ('D01', 'D02', False), ('D02', 'D02', True), ('D02', 'D01', False)):
            r = self.judge('part in slot ' + end, order); self.assertEqual(r['ordered_slot'], order); self.assertAlmostEqual(r['front_depth_end_mm'], 462., delta=.1)
            self.assertEqual([v for k, v in r['criteria'].items() if k.split()[0] == '7'], [good], (order, end, r['place_mm']))
            if not good: self.assertEqual([k for k, v in r['place_mm'].items() if v < 0], ['target_divider_D01'])
        for order in ('D01', 'D02'):                                                  # changes the slot in the middle of the last second: right for neither order
            r = self.judge('part in slot D01, then D02', order); self.assertEqual([v for k, v in r['criteria'].items() if k.split()[0] == '7'], [False], r['place_mm'])

    def test_directions_of_the_drift(self):
        """4 mm/s in one direction of the room for 3 s: 12 mm there, 4 mm over the budget. Into the rack it breaks the criterion, but not the planner's rule."""
        for fault, key, other in (('part sideways', 'sideways_mm', 'down_mm'), ('part sinks', 'down_mm', 'sideways_mm')):
            x = self.judge(fault)['pictures'][0]; w = x['worst_point_then']; self.assertAlmostEqual(w[key], 12., delta=.05); self.assertAlmostEqual(w[other], 0., delta=.05); self.assertAlmostEqual(w['into_the_rack_mm'], 0., delta=.05)
            self.assertAlmostEqual(x['sideways_or_down_above_budget_mm'], 4., delta=.05); self.assertAlmostEqual(x['drift_above_budget_mm'], 4., delta=.05)
        x = self.judge('part slips')['pictures'][0]; w = x['worst_point_then']                                    # along the wrist
        self.assertAlmostEqual(np.linalg.norm([w['sideways_mm'], w['down_mm'], w['into_the_rack_mm']]), w['total_mm'], delta=.02); self.assertLess(x['sideways_or_down_above_budget_mm'], x['drift_above_budget_mm'])


if __name__ == '__main__':
    unittest.main()
