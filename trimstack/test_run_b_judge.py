"""Evaluation of a run B on made-up records: one good run and one planted fault per criterion. Kinematics only, the robot stands away from the racks and
the "full depth" is where the part of the made-up run ends. Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_judge"""
import contextlib
import hashlib
import io
import json
import os
import re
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

    source, says = 'S15', {}          # slot whose part is in the hand, and what the files say when they do not tell the truth: dict(order=..., config=...)

    def record(self, folder, fault='', order='D01'):
        d, w, p = mj.MjData(M), M.body('right_wrist_yaw_link').id, M.body('part_' + self.source).id; pa, free = M.jnt_qposadr[M.body_jntadr[p]], M.jnt_qposadr[M.body_jntadr[M.body('pelvis').id]]
        ts = np.arange(41) / 10.; rel, R0 = np.array([0.2972, 0.09, -0.0954]), Rot.from_rotvec([-1.228, 0.275, 0.566]).as_matrix(); q0 = M.qpos0.copy(); q0[free:free + 3] = [-1.6, 0., .79]
        t_rows = np.arange(0., 1.001, .01); q_rows = self.HOLD + np.outer(3 * t_rows ** 2 - 2 * t_rows ** 3, np.full(8, .05)); out = []
        d.qpos[:] = q0; mj.mj_kinematics(M, d); foot0 = d.xpos[M.body('left_ankle_roll_link').id].copy()
        for t in ts:
            q = q0.copy(); q[self.ADR] = [np.interp(t - 1., t_rows, c) for c in q_rows.T]; late = t > 2.5
            if fault == 'arm lags' and t > 1.: q[self.ADR[3]] += .03
            if fault.startswith('left hand at the part') and late: q[[M.joint('left_%s_joint' % n).qposadr[0] for n in ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow')]] = float(fault.split()[-1]) * np.array([-.43829, -.17884, -.51694, .64275])      # factor 1: 9 mm
            if fault.startswith('wrist pitch ') and late: q[self.ADR[5]] = float(fault.split()[-1])
            if fault == 'waist leans': q[[M.joint('waist_%s_joint' % n).qposadr[0] for n in ('roll', 'pitch')]] = np.array([-.02, .03]) + late * np.array([-.0016, .0085])      # leans from the first row on, and a little more later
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
            if fault.startswith('in the hand '):                                                              # true pose since 0.5 s: turned about the grip line, about another axis through it, or shifted; back again when leg 1 starts, or after its first row
                from .run_b_assembly import turned
                L = J.TURN_UP_TO_F1; TURN_AXIS, g = np.array(L['axis']), np.array(L['point_m'])
                X0 = np.eye(4); X0[:3, :3], X0[:3, 3] = R0, rel; kind, size = fault[12:].split(' by '); size = float(size.split(',')[0]) if .5 <= t < LEG1_AT + (.05 if fault.endswith('first row of leg 1') else 0.) else 0.
                if kind == 'turned': X0 = turned(X0, size, L)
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
                    slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000, CORRECT_LEG2_TICKS=1000), numpy_huge_pages=False, nice=5, jobs=[dict(name=n, t_start=20. * k, wall_s=1., slot_s=8., late=fault == 'late', load=30. + k, free_gb=40. - k) for k, n in enumerate(J.JOBS)], row_check=dict(part_wall=23.11, part_shelf=29.68, part_other_rack=19.43), rest_at_stop=None)
        live['jobs'][0]['t_start'] = 0.; live['first_estimate'] = W.tolist(); live['stage1_start'] = dict(t=1., rest=dict(ok=True, wrist_mm_s=[.1, .2], gyro_deg_s=.01), wrist_estimate_age_s=1., base_shift=[1e-4] * 3 + [0.] * 3)
        if fault == 'first estimate 10 mm wrong': live['first_estimate'][2][3] += .01
        if 'header 14 mm' in fault: live['row_check']['part_other_rack'] = 14.
        if 'shelf 8 mm' in fault: live['row_check']['part_shelf'] = 8.
        if fault == 'no row check': live['row_check'] = None
        if fault == 'row check without the header': del live['row_check']['part_other_rack']
        if fault == 'error at the first picture': live['errors'] = [[1.5, 'IndexError: x']]
        if fault == 'errors not recorded': del live['errors']
        if fault == 'place of the turn is empty': live['turn'] = None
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
        for name, x in (('config.json', dict(transfer=order, slot=self.says.get('config', self.source))), ('order.json', dict(order=dict(source=self.says.get('order', self.source), destination=order))), ('audit.json', audit), ('insert_log.json', {} if fault == 'other run' else dict(run_b=live))):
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
            self.record(folder, fault, order)
            if self.drift is None: return J.judge(folder)                       # a log as up to r2: no numbers of the drift rule
            f = os.path.join(folder, 'insert_log.json'); x = json.load(open(f)); x['run_b'].update({k: v for k, v in dict(dict(drift_rule=self.drift or None, part_limit_mm=1., rack_check=dict(setting='log'), goal_choice=dict(body=True, lift_mm=6.), waist_law='diff', rest_rules=dict(height='legs', still=True, wait_s=5.), cap_s=90.), **self.logged).items() if v is not None})
            for k in [k for k, v in self.logged.items() if v is None]: x['run_b'].pop(k, None)      # a log that does not name it
            with open(f, 'w') as g: json.dump(x, g)
            if self.registration is not None:
                with open(os.path.join(folder, 'registration.txt'), 'w') as g: g.write(self.registration)
            return J.judge(folder, None if self.registration is None else os.path.join(folder, 'registration.txt'))

    drift = registration = None; logged = {}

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
    def test_settings_against_the_registration(self):
        """Log and registration name the same settings, or the run is INVALID: also when the log names none. Criterion 5 takes the numbers of the log. The sha256 of the text that was compared is in the result."""
        import hashlib
        from .run_b_live import SETTINGS_BLOCK
        lines = 'TRIM_RUN_B_DRIFT_A_MM=2.0', 'TRIM_RUN_B_DRIFT_B_MM_S=2.0', 'TRIM_RUN_B_BODY_MOTION_MM=5.2,0.1,1.9;0.7,0.1,0.9', 'TRIM_RUN_B_ARM_LAG_MM=0.5,0.1,0.8', 'TRIM_RUN_B_MOVED_PART_MM=1.0', 'TRIM_RUN_B_RACK_CHECK=log', 'TRIM_RUN_B_GOAL_BODY=1', 'TRIM_RUN_B_STOP_LIFT_MM=6', 'TRIM_WAIST_LAW=diff', 'TRIM_RUN_B_REST_HEIGHT=legs', 'TRIM_RUN_B_REST_STILL=1', 'TRIM_RUN_B_PICTURE_AFTER_S=1.0', 'TRIM_RUN_B_STOP_PICTURE_AFTER_S=0.5', 'TRIM_RUN_B_CPUS=0-1', 'TRIM_RUN_B_CAP_S=90', 'TRIM_RUN_B_LATE=refuse'
        text = 'Up to r2: TRIM_RUN_B_DRIFT_A_MM=3.0\n' + '\n'.join((SETTINGS_BLOCK[0], *lines, SETTINGS_BLOCK[1])) + '\n'; good = dict(a_mm=2., b_mm_s=2., body_mm=[[5.2, .1, 1.9], [.7, .1, .9]], lag_mm=[.5, .1, .8]); name = '0 valid: settings of the run as registered'
        def run(drift, registration, fault='', **logged):
            with mock.patch.object(type(self), 'drift', drift), mock.patch.object(type(self), 'registration', registration), mock.patch.object(type(self), 'logged', logged): return self.at_the_end(fault)
        r = run(good, text); self.assertTrue(r['all'], r['criteria']); self.assertEqual((r['invalid'], r['criteria'][name], r['registration_sha256']), ('', True, hashlib.sha256(text.encode()).hexdigest())); self.assertNotIn(name, self.good['criteria'])
        lost = lambda k: {x: v for x, v in good.items() if x != k}
        turn = dict(axis=[0., 0., 1.], point_m=[.1, 0., 0.], deg=[3., 6.], shift_m=0., source='own_pictures:' + '4' * 64); named = text.replace(lines[0], 'TRIM_RUN_B_TURN=0,0,1;0.1,0,0;3,6;0\nTRIM_RUN_B_TURN_SOURCE=own_pictures:%s\n' % ('4' * 64) + lines[0])
        r = run(good, named, turn=turn); self.assertTrue(r['all'], r['criteria']); self.assertEqual(r['invalid'], '')
        late = dict(setting=dict(check_s=2.5, shift_mm=5., turn_deg=6.), t_picture=0., W=np.eye(4).tolist()); pic = text.replace(lines[0], 'TRIM_RUN_B_LATE_PICTURE=2.5;5.0,6.0\n' + lines[0]); r = run(good, pic, late_picture=late, first_estimate=late['W']); self.assertEqual((r['criteria'][name], r['invalid'], r['missing_in_the_record']), (True, '', ['wrist estimate, late picture']))      # this record has the setting, but no calculation of it: that is noticed on its own (criterion 1)
        r = run(good, pic, late_picture=dict(setting=late['setting'])); self.assertFalse(r['criteria'][name]); self.assertEqual(r['invalid'], 'late picture: the setting is on and stage 1 was played, but the log holds no accepted pose of it')
        limits = 'refuse:2.0,1.8;2.9,2.0,2.9;4.5,1.7'; rack = text.replace('RACK_CHECK=log', 'RACK_CHECK=' + limits); checked = [dict(leg=1, t_picture=1., rule=0), dict(leg=2, t_picture=4., rule=0)]; r = run(good, rack, rack_check=dict(setting=limits, records=checked)); self.assertEqual((r['criteria'][name], r['invalid'], r['missing_in_the_record'], r['all']), (True, '', [], True))
        for change, leg in (((0, dict(rule=None)), 1), ((1, dict(rule=None)), 2), ((0, dict(rule=3)), 1), ((1, dict(rule='error')), 2), ((0, dict(t_picture=.5)), 1), ((1, dict(leg=1)), 2), (None, 0)):      # refuse: the end of the path needs an accepted check of the last picture of each leg
            records = [dict(x, **(change[1] if change and change[0] == i else {})) for i, x in enumerate(checked)] if change else []; r = run(good, rack, rack_check=dict(setting=limits, records=records)); why = ['rack check of leg %d' % leg] if change else ['rack check of leg 1', 'rack check of leg 2']
            with self.subTest(change): self.assertEqual((r['missing_in_the_record'], [k[:2] for k, v in r['criteria'].items() if not v], r['all']), (why, ['1 '], False))
        r = run(good, rack, rack_check=dict(setting=limits, records=[dict(leg=1, t_picture=.2, rule=None)] + checked)); self.assertTrue(r['all'], r['criteria'])      # a first picture that the correction refused, then a good one
        self.assertEqual(run(good, text, rack_check=dict(setting='log', records=[]))['missing_in_the_record'], [])                        # setting log decides nothing
        s15 = dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1500, CORRECT_LEG2_TICKS=1000); slots = text.replace(lines[0], 'TRIM_RUN_B_SLOTS_S=1.5,1.0,7.0\n' + lines[0]); r = run(good, slots, slots=s15, before_stage1_s=7.); self.assertEqual((r['criteria'][name], r['invalid']), (True, ''))
        with self.assertRaisesRegex(ValueError, 'names no turn of the part'): self.at_the_end('place of the turn is empty')      # never the old numbers in silence
        for drift, reg, why, logged in ((dict(good, a_mm=3.), text, "drift: log {'a_mm': 3.0", {}), (dict(good, b_mm_s=2.5), text, 'drift: log', {}), (dict(good, body_mm=[[5.2, .1, 1.9], [.7, .1, .8]]), text, 'drift: log', {}), (dict(good, body_mm=[[.1, 5.2, 1.9], [.7, .1, .9]]), text, 'drift: log', {}),
                                        (dict(good, lag_mm=[.5, .1, .7]), text, 'drift: log', {}), (good, text, 'part_limit_mm: log 0.9, registration 1.0', dict(part_limit_mm=.9)), (good, text, 'rack_check: log off, registration log', dict(rack_check=dict(setting='off'))), (good, text, 'goal_choice: log', dict(goal_choice=dict(body=True, lift_mm=4.))), (good, text, 'rest_rules: log', dict(rest_rules=dict(height='fixed', still=True, wait_s=5.))), (good, text, 'waist_law: log off, registration diff', dict(waist_law='off')), (good, text, 'goal_choice: log', dict(goal_choice=dict(body=False, lift_mm=6.))), (good, None, 'no registration given', {}),
                                        (good, text, 'waits: log', dict(waits=dict(picture_after_s=1., stop_picture_after_s=.6))), (good, text, 'waits: log', dict(waits=dict(picture_after_s=1.1, stop_picture_after_s=.5))), (good, text, 'processors: log [0, 1, 2], registration [0, 1]', dict(processors=[0, 1, 2])),
                                        (good, text.replace(lines[0], 'TRIM_LEG_LOAD=1\n' + lines[0]), 'leg_load: log None, registration 1', {}), (good, text.replace(lines[0], 'TRIM_LEG_LOAD=1\n' + lines[0]), 'leg_load: log 0, registration 1', dict(leg_load='0')), (good, text, 'leg_load: log 1, registration None', dict(leg_load='1')),
                                        (good, pic, 'late_picture: log None, registration {', {}), (good, pic, 'late_picture: log off, registration {', dict(late_picture=dict(setting='off'))), (good, text, 'late_picture: log off, registration None', dict(late_picture=dict(setting='off'))), (good, pic, 'late_picture: log {', dict(late_picture=dict(setting=dict(late['setting'], shift_mm=6.)))),
                                        (good, rack, 'rack_check: log log, registration refuse:2.0,1.8', {}), (good, rack, 'rack_check: log refuse:2.0,1.8;2.9,2.0,2.9;4.5,1.8, registration refuse', dict(rack_check=dict(setting=limits[:-1] + '8', records=checked))),
                                        (good, slots, "slots: log {'W_ESTIMATE_TICKS': 1000, 'CORRECT_TICKS': 1000", {}), (good, text, 'slots: log {', dict(slots=s15)), (good, slots, 'slots: log {', dict(slots=dict(s15, CORRECT_LEG2_TICKS=1500), before_stage1_s=7.)), (good, slots, 'slots: log {', dict(slots=s15, before_stage1_s=6.)), (good, slots, 'slots: log {', dict(slots=s15)), (good, slots, 'does not name slots', dict(slots=None)),
                                        (good, named, 'turn: log None, registration {', {}), (good, text, 'turn: log {', dict(turn=turn)), (good, named, 'turn: log {', dict(turn=dict(turn, deg=[3., 7.]))), (good, named, 'turn: log {', dict(turn=dict(turn, source='own_pictures:' + '5' * 64))),
                                        (good, text, 'cap_s: log 80.0, registration 90.0', dict(cap_s=80.)), (good, text, 'late: log mark, registration refuse', dict(late='mark')), (good, text, 'does not name cap_s', dict(cap_s=None)),
                                        (lost('a_mm'), text, 'are needed, no default', {}), (lost('b_mm_s'), text, 'are needed, no default', {}), (dict(good, a_mm='two'), text, 'a_mm must be above 0', {}), (dict(good, body_mm=7), text, 'are needed, no default', {}),
                                        ({}, text, 'the log of the run does not name drift_rule', {}), ({}, text, 'does not name drift_rule, part_limit_mm, rack_check, goal_choice, waist_law, rest_rules', dict(part_limit_mm=None, rack_check=None, goal_choice=None, waist_law=None, rest_rules=None)), (good, text, 'does not name rack_check', dict(rack_check=None)), (lost('lag_mm'), text, 'are needed, no default', {}),
                                        (good, text.replace('A_MM=2.0', 'A_MM=OPEN'), 'is not NAME=value', {}), (good, text.replace(lines[2] + '\n', ''), 'without TRIM_RUN_B_BODY_MOTION_MM', {}), (good, '\n'.join(lines), 'exactly one settings block', {})):
            with self.subTest(why):
                r = run(drift, reg, **logged); self.assertFalse(r['all']); self.assertFalse(r['criteria'][name]); self.assertIn(why, r['invalid']); marked, late_on = logged.get('late') == 'mark', isinstance((logged.get('late_picture') or {}).get('setting'), dict); self.assertEqual([k[:2] for k, v in r['criteria'].items() if k != name and not v], ['8 '] if marked else ['1 '] if late_on else [], r['criteria'])      # late results only marked: not the exact mode either
        self.assertFalse(run(good, text, 'part slips')['all']); r = run(dict(good, a_mm=2.5, b_mm_s=10.), text.replace('A_MM=2.0', 'A_MM=2.5').replace('MM_S=2.0', 'MM_S=10'), 'part slips'); self.assertTrue(r['all'], r['criteria']); self.assertIn('5 drift of the part in the hand within 10.0 mm/s x time + 2.5 mm', r['criteria'])

    def test_reported_motion_of_body_and_arm(self):
        """Reported only. The stand alone: waist yaw and arm move in the good run, too, and count for nothing. Pelvis 4 mm to the wall after the picture: 4 mm there. The arm 30 mrad behind its command: seen in the lag, not in the body."""
        g = self.good; self.assertLess(max(g['body_motion_mm']['leg 1']['measured']), .01); self.assertEqual(g['body_motion_mm']['leg 1']['set'], None); self.assertLess(max(g['arm_lag_mm']['measured']['leg1']), .01)
        r = self.at_the_end('body moves')['body_motion_mm']['leg 1']['measured']; self.assertEqual(r[1:], [0., 4., 4.]); self.assertEqual(r[0], 0.)
        r = self.at_the_end('arm lags'); self.assertLess(max(r['body_motion_mm']['leg 1']['measured']), .01); self.assertGreater(max(r['arm_lag_mm']['measured']['leg1']), 5.)
        import contextlib, io, sys
        with mock.patch.object(type(self), 'drift', dict(a_mm=2., b_mm_s=2., body_mm=[[5., .1, 3.], [.7, .1, .9]], lag_mm=[.5, .1, .8])), mock.patch.object(sys, 'argv', ['x']):
            res = self.at_the_end('body moves'); text = io.StringIO()
            with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=res), contextlib.redirect_stdout(text): J.main(['x', folder, os.path.join(folder, 'out.json')])
        self.assertIn('ASSUMPTION EXCEEDED: body motion of leg 1 towards the opposite wall: planned 3.00 mm, measured 4.00 mm\n', text.getvalue()); self.assertEqual(text.getvalue().count('ASSUMPTION EXCEEDED'), 1)
        r = self.at_the_end('refused at once'); self.assertIsNone(r['body_motion_mm']['leg 1']['measured']); self.assertIsNone(r['stage1_body_mm']['measured'])

    def test_lag_of_both_legs_and_the_four_conditions_are_printed(self):
        import contextlib, io, sys
        def printed(res):
            text = io.StringIO()
            with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=res), mock.patch.object(sys, 'argv', ['x']), contextlib.redirect_stdout(text): J.main(['x', folder, os.path.join(folder, 'out.json')])
            return text.getvalue().splitlines()
        from .run_b_live import start_conditions
        record, stand = dict(z_source='legs', t=32.3, still_since=31.846, soles=dict(mean_of_s=[32.001, 32.3])), dict(first_s=31.846, heights=[dict(ok=True, at_s=32.3)]); met = start_conditions(record, stand, 1.5)
        with mock.patch.object(type(self), 'drift', dict(a_mm=1.5, b_mm_s=2., body_mm=[[5., .1, 3.], [.7, .1, .9]], lag_mm=[.6, .1, .8])), mock.patch.object(type(self), 'logged', dict(self.logged, start_conditions=met)): res = self.at_the_end('arm lags')
        self.assertEqual(res['start_conditions'], met); lines = printed(res)
        for leg in ('leg1', 'leg2'):
            x = res['arm_lag_mm']['measured'][leg]; self.assertGreater(max(x), 5.); self.assertIn('arm behind its command in %s, same sides (reported): plan value [0.6, 0.1, 0.8] mm, measured %s mm' % (leg, x), lines); self.assertTrue([y for y in lines if y.startswith('ASSUMPTION EXCEEDED: lag of the arm in %s towards' % leg)], lines)
        have = [y for y in lines if y.startswith('condition of the registration, ')]; self.assertEqual([y.split()[4] for y in have], ['height_from_the_legs', 'record_after_standstill', 'a_for_this_height', 'refused_height']); self.assertTrue(all(' MET: ' in y and 'NOT' not in y for y in have), have)
        res['start_conditions'] = start_conditions(None, dict(first_s=31.846, heights=[dict(ok=False), dict(ok=False)]), 1.5); res['arm_lag_mm']['measured'] = {}; lines = printed(res)
        self.assertEqual([' NOT MET: ' in y for y in lines if y.startswith('condition of')], [True, True, True, False]); self.assertIn('arm behind its command in leg2: not played', lines); self.assertFalse([y for y in lines if y.startswith('ASSUMPTION EXCEEDED: lag')])
        res['start_conditions'] = None; self.assertIn('conditions of the registration: NO RECORD', printed(res))

    def test_shift_before_row_0_is_printed_by_side(self):
        import contextlib, io, sys
        s = lambda a, b, c: {'part_z-': a, 'part_y-': b, 'part_y+': c}; text = io.StringIO(); self.assertEqual(self.good['before_row_0'], [])
        rows = [dict(leg=1, part_mm=s(.47, -.1, .5), body_mm=s(1.6, .5, .5), reserve_mm=s(3.27, 9., 4.), left_mm=s(3.27, 9., 4.)), dict(leg=2, part_mm=s(.2, .1, 0.))]      # the second one as older logs have it
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=dict(self.good, before_row_0=rows, waist_added=dict(setting='diff', calls=17000, roll_nm=1.634, pitch_nm=4.93))), mock.patch.object(sys, 'argv', ['x']), contextlib.redirect_stdout(text): J.main(['x', folder, os.path.join(folder, 'out.json')])
        lines = text.getvalue().splitlines(); self.assertIn('waist law diff (reported): largest added torque roll 1.63 Nm, pitch 4.93 Nm, 17000 ticks', lines); start = 'part between picture and row 0 of leg %d, towards shelf / divider / opposite wall (reported): '
        self.assertIn(start % 1 + '0.47 / -0.10 / 0.50 mm; body motion allowed for 1.60 / 0.50 / 0.50, reserve of the drift rule 3.27 / 9.00 / 4.00, left 3.27 / 9.00 / 4.00', lines); self.assertIn(start % 2 + '0.20 / 0.10 / 0.00 mm', lines)
        for x, want in ((dict(setting='diff'), 'waist law diff (reported): SET, BUT IT DID NOT ACT'), (dict(setting='diff', calls=1, roll_nm=0., pitch_nm=0.), 'waist law diff (reported): SET, BUT IT DID NOT ACT'), (dict(setting='off'), None)):
            text = io.StringIO()
            with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=dict(self.good, waist_added=x)), mock.patch.object(sys, 'argv', ['x']), contextlib.redirect_stdout(text): J.main(['x', folder, os.path.join(folder, 'out.json')])
            self.assertEqual([y for y in text.getvalue().splitlines() if y.startswith('waist law')], [want] if want else [])

    def test_6_body(self): self.breaks(6, 'body moves', 'body turns')
    def test_6_by_axis_is_reported(self):
        """Every heading at the start, a start that already leans, and three small turns at once: found by axis. And the planted turn of a whole run: all of it about the vertical."""
        for h in (0., 1.2, -2.8):
            level = Rot.from_euler('z', h); first = level * Rot.from_euler('y', .05); axes = level.as_matrix()
            for turn in ((.4, 0., 0.), (0., .455, 0.), (0., 0., -.3), (.04, .456, .308)):
                now = Rot.from_rotvec(np.radians(axes @ turn)) * first; v = J.by_axis(np.array([first.as_quat(), now.as_quat()])); self.assertLess(abs(v[0]).max(), 1e-9); self.assertLess(abs(v[1] - turn).max(), 1e-9); self.assertAlmostEqual(np.linalg.norm(v[1]), np.degrees((first.inv() * now).magnitude()), 9)
            self.assertLess((Rot.from_rotvec(np.radians(axes @ (0., .4, 0.))) * first).as_matrix()[2, 0], first.as_matrix()[2, 0])      # pitch above 0 is a lean forward: the forward axis points further down
        r = self.at_the_end('body turns'); x = r['body_turn_by_axis']; self.assertEqual(x['end_deg'], [0., 0., .6]); self.assertEqual((x['end_total_deg'], x['largest_deg']), (.6, [0., 0., .6])); self.assertEqual(x['end_total_deg'], r['body_turn_deg']); self.assertEqual(x['waist_end_mrad'][1:], [0., 0.])
        self.assertAlmostEqual(x['waist_end_mrad'][0], 50., 1)      # waist yaw is part of the path: 0.05 rad in the synthetic run
        x = self.at_the_end('waist leans')['body_turn_by_axis']; self.assertEqual((x['waist_end_mrad'][1:], x['waist_largest_mrad'][1:]), ([-1.6, 8.5], [1.6, 8.5]))      # against the first row, not against zero

    def test_distances_by_axis_and_waist_are_printed(self):
        import contextlib, io, sys
        text = io.StringIO(); x = dict(end_deg=[.041, .456, .308], end_total_deg=.551, largest_deg=[.041, .456, .308], waist_end_mrad=[-49.3, -1.61, 8.5], waist_largest_mrad=[760.65, 5.92, 8.76]); legs = dict(leg1=dict(part_rack=22.1, hand_rack=80.), leg2=dict(part_rack=11.04, hand_rack=9.))
        res = dict(self.good, body_turn_by_axis=x, true_in_leg_mm=legs, planned_margins_mm=dict(leg1={'part_z-': 34.28, 'part_y-': 26.69, 'part_y+': 27.39, 'hand': 149.4}, leg2=None))
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=res), mock.patch.object(sys, 'argv', ['x']), contextlib.redirect_stdout(text): J.main(['x', folder, os.path.join(folder, 'out.json')])
        SPAN = 'Not the same definition: believed over the planned rows to these sides, true over all rows of the record from the start of this leg to the start of the next one or the end'
        for line in ('body turn since the take-over by axis (reported, no limit): at the end total 0.551 deg, roll +0.041, pitch +0.456, about the vertical +0.308; largest 0.041 / 0.456 / 0.308', 'waist since the take-over (reported): at the end roll -1.61 mrad, pitch +8.50 mrad, yaw (commanded) -49.3 mrad; largest roll 5.92, pitch 8.76',
                     'distances in leg1: the program believed part to shelf / divider / opposite wall 34.28 / 26.69 / 27.39, hand 149.40 mm; true, to both racks and all other parts: part 22.10, hand 80.00 mm (80 = that or more). ' + SPAN, 'distances in leg2: the program believed NOT RECORDED; true, to both racks and all other parts: part 11.04, hand 9.00 mm (80 = that or more). ' + SPAN):
            self.assertIn(line, text.getvalue().splitlines())
        text = io.StringIO()
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=dict(res, rack_refuses=True)), mock.patch.object(sys, 'argv', ['x']), contextlib.redirect_stdout(text): J.main(['x', folder, os.path.join(folder, 'out.json')])
        self.assertIn('distances in leg1: the program calculated with the smaller distance of planner and picture for each side (the planner alone: record of the rack check) part to shelf / divider / opposite wall 34.28 / 26.69 / 27.39, hand 149.40 mm; true, ', text.getvalue()); self.assertNotIn('the program believed', text.getvalue())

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
        self.assertEqual((self.good['range_in_stage1']['error_of_the_estimate_mm'], self.at_the_end('first estimate 10 mm wrong')['range_in_stage1']['error_of_the_estimate_mm']), (0., 10.))      # reported: estimate against the true pose at that picture
        for fault, limit in (('shifted by 4.8, header 14 mm', 4.), ('shifted by 4.8, shelf 8 mm', 3.), ('shifted by 3.5, header 14 mm', 4.), ('shifted by 4.8', 9.3)):      # the stand of this run leaves less than that of dry run A
            r = self.at_the_end('in the hand ' + fault); self.assertAlmostEqual(r['range_in_stage1']['limit']['farthest_point_mm'], limit, delta=1e-6); self.assertEqual(r['criteria']['10 part inside the range that was checked for stage 1'], r['range_in_stage1']['value']['farthest_point_mm'] <= limit, fault)
        self.breaks(10, 'no row check', 'row check without the header')
        other = dict(axis=[0., 0., 1.], point_m=[.15, .05, 0.], deg=[2.9, 6.], shift_m=-.001, source='own_pictures:' + '4' * 64); from .run_b_assembly import turned; W = np.eye(4); P = part_points(); far = lambda pose, turn: J.checked_range(W, W, [pose], P, turn)[0]['farthest_point_mm']
        for a in (0., 2.9, 5.): self.assertLess(far(turned(W, a, other), other), .3)
        self.assertGreater(far(turned(W, 5., other), J.TURN_UP_TO_F1), 5.); self.assertGreater(far(turned(W, 5., J.TURN_UP_TO_F1), other), 5.)              # a turn about another line than the checked one is noticed
        with tempfile.TemporaryDirectory() as folder:                                       # the turn that the log names counts, not the old numbers
            self.record(folder); f = os.path.join(folder, 'insert_log.json'); x = json.load(open(f)); x['run_b']['turn'] = dict(other, deg=[2.9, 5.])
            with open(f, 'w') as g: json.dump(x, g)
            self.assertEqual(J.judge(folder)['range_in_stage1']['turn_checked_deg'], 5.)
        from .run_b_assembly import turned                                                  # late picture before stage 1: the range counts from that picture and its pose; the part has turned by 6.5 deg at 0.5 s, before it
        with tempfile.TemporaryDirectory() as folder:
            self.record(folder, 'in the hand turned by 6.5, also in the first row of leg 1'); f = os.path.join(folder, 'insert_log.json'); base = open(f).read(); own = '10 part inside the range that was checked for stage 1'; W1 = np.array(json.loads(base)['run_b']['first_estimate']); W2 = turned(W1, 6.5, J.TURN_UP_TO_F1).tolist(); setting = dict(check_s=2.5, shift_mm=5., turn_deg=6.)
            def told(late, first, job=True):
                x = json.loads(base); x['run_b'].update(late_picture=late, first_estimate=first)
                if job: x['run_b']['jobs'].append(dict(x['run_b']['jobs'][0], name='wrist estimate, late picture', t_start=300.))
                with open(f, 'w') as g: json.dump(x, g)
                return J.judge(folder)
            r = told(dict(setting=setting, t_picture=.7, W=W2), W2); v = r['range_in_stage1']; self.assertTrue(r['criteria'][own], v); self.assertLess(v['value']['turn_deg'], .01); self.assertEqual((v['age_at_the_start_s'], v['picture'], r['stage1_body_mm']['since'], v['error_of_the_estimate_mm']), (.3, 'late', 'late picture', 0.)); self.assertEqual(r['missing_in_the_record'], []); self.assertIn(.7, r['estimates_without_their_picture'])
            r = told(dict(setting=setting, t_picture=.7, W=W2), W1.tolist()); self.assertIn('no accepted pose', r['invalid']); self.assertEqual(r['range_in_stage1']['picture'], 'first')      # the log has a late pose, but the run went on with another one
            self.assertFalse(told(dict(setting=setting, t_picture=.2, W=W2), W2)['criteria'][own])                                        # a picture before the part turned does not show that pose
            for late in (dict(setting=setting, t_picture=.7), dict(setting='off'), None): r = told(late, W1.tolist()); self.assertFalse(r['criteria'][own]); self.assertEqual((r['range_in_stage1']['picture'], r['range_in_stage1']['age_at_the_start_s'], r['stage1_body_mm']['since'], 'no accepted pose' in r.get('invalid', '')), ('first', 1., 'plan', bool(late) and late['setting'] != 'off'))      # no accepted late pose: the first picture counts, and with the setting on the run is INVALID
            self.assertEqual(told(dict(setting=setting, t_picture=.7, W=W2), W2, job=False)['missing_in_the_record'], ['wrist estimate, late picture']); self.assertEqual(told(dict(setting='off'), W1.tolist(), job=False)['missing_in_the_record'], [])
            for late, first, words, no in ((dict(setting=setting, t_picture=.7, W=W2), W2, 'part in the hand from the late wrist picture to the start of leg 1: error of that estimate against the true pose (reported) 0.00 mm; turn_deg', 'INVALID'),
                                           (dict(setting=setting), W1.tolist(), 'INVALID RUN: late picture: the setting is on and stage 1 was played', 'not those of the registration'), (None, W1.tolist(), 'part in the hand from the first wrist picture to the start of leg 1: error of', 'INVALID')):
                told(late, first)
                with contextlib.redirect_stdout(io.StringIO()) as out: J.main(['x', folder, os.path.join(folder, 'out_%s.json' % words[:7].strip() + str(late is None))])
                self.assertIn(words, out.getvalue()); self.assertNotIn(no, out.getvalue()); self.assertIn('body motion since the ' + ('late picture' if 'W' in (late or {}) else 'plan'), out.getvalue())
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
        with open(os.path.join(os.path.dirname(J.__file__), 'own_links_v2.py'), 'rb') as f: self.assertEqual(hashlib.sha256(f.read()).hexdigest(), '3697e7abaef219b3ed760718280b5dc804a791c1af102ceba1aaaebd8125e009')      # the reviewed file (abc22142d712), since then only without a default for the held part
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

    def test_the_part_of_the_order_is_judged(self):
        """The same run with the part of S13 gives the same numbers as with that of S15; only names differ. The held part comes from the order of the record, never from a default."""
        # without the random name of the folder, which stands in the text about a missing file
        flat = lambda r: re.sub(r'/tmp\w*', '/tmp', json.dumps({k: v for k, v in r.items() if k != 'held_part'}, sort_keys=True, default=str)); self.assertEqual(self.good['held_part'], 'part_S15')
        self.source = 'S13'; other = self.at_the_end(); self.assertEqual(other['held_part'], 'part_S13'); self.assertTrue(other['all'], other['criteria']); self.assertEqual(flat(other).replace('part_S13', 'part_S15'), flat(self.good))
        bad = self.at_the_end('part slips'); self.assertFalse(bad['all']); del self.source; self.assertEqual(flat(bad).replace('part_S13', 'part_S15'), flat(self.at_the_end('part slips')))

    def test_the_wrong_part_is_noticed(self):
        """Planted: the hand holds one part, the files name the other one, which lies in the source rack. Such a run must not pass, and the files must agree."""
        for held, named in (('S13', 'S15'), ('S15', 'S13')):
            with self.subTest(held=held, named=named):
                self.source, self.says = held, dict(order=named, config=named); r = self.at_the_end(); wrong = [int(k.split()[0]) for k, v in r['criteria'].items() if not v]
                self.assertEqual(r['held_part'], 'part_' + named); self.assertFalse(r['all']); self.assertIn(3, wrong); self.assertIn(5, wrong); self.assertIn('NOT JUDGED', r['own_surface']['leg2']['pair'][0])
        for logged, text in (('part_S15', ''), ('part_S13', 'held part: part_S13 in the log of run B, part_S15 in the order')):      # what the policy process itself named
            with self.subTest(logged=logged), mock.patch.object(type(self), 'drift', {}), mock.patch.object(type(self), 'logged', dict(held_part=logged)):      # drift {}: only then the record gets the fields of logged
                self.source, self.says = 'S15', dict(order='S15', config='S15')
                if not text: self.assertTrue(self.at_the_end()['all']); continue
                with self.assertRaisesRegex(ValueError, text): self.at_the_end()
        for says, text in ((dict(order='S13'), 'S13 in order.json, S15 in config.json'), (dict(order=None), 'None in order.json'), (dict(order='S14', config='S14'), 'the part of S13 or S15 \\(got S14'), (dict(order='S07', config='S07'), 'got S07'), (dict(order=None, config=None), 'got None'), (dict(order='D01', config='D01'), 'got D01')):
            with self.subTest(says), self.assertRaisesRegex(ValueError, text): self.source, self.says = 'S15', says; self.judge()
        del self.source, self.says

    def test_both_parts_are_the_same(self):
        """Mass, inertia and every shape of part_S13 and part_S15, bit by bit in the scene; against the model of the planner the inertia only within rounding. Any difference is found by name and refuses the evaluation."""
        from . import arm_fk
        m = J.model(os.path.join(ROOT, 'g1_free.xml')); plan = arm_fk.build_arm_model_from_design(ROOT); diff = lambda: J.part_difference(m, 'part_S13', m, 'part_S15')
        self.assertEqual(diff(), ''); self.assertIn('shapes', J.part_difference(m, 'part_S01', m, 'part_S15')); self.assertEqual(J.part_difference(m, 'part_S25', m, 'part_S25'), '')
        for n in ('part_S13', 'part_S15'): self.assertEqual(J.part_difference(m, n, plan, arm_fk.PART_BODY, 1e-8), ''); self.assertIn('body inertia', J.part_difference(m, n, plan, arm_fk.PART_BODY))
        b = m.body('part_S13').id; g = [k for k in range(m.ngeom) if m.geom_bodyid[k] == b]; mesh = m.geom_dataid[g[1]]
        for field, k, text in (('body_mass', b, 'body mass'), ('body_quat', (b, 0), 'body quat'), ('body_inertia', (b, 2), 'body inertia'), ('body_ipos', (b, 1), 'body ipos'), ('geom_pos', (g[5], 0), 'shape 5: pos'), ('geom_friction', (g[7], 0), 'shape 7: friction'), ('geom_contype', g[-1], 'shape %d: contype' % (len(g) - 1)),
                               ('geom_solimp', (g[2], 1), 'shape 2: solimp'), ('geom_margin', g[3], 'shape 3: margin')):
            with self.subTest(text):
                a = getattr(m, field); old = a[k].copy(); a[k] = old + 1 if field == 'geom_contype' else np.nextafter(old, 9.)          # the smallest step there is
                try:
                    self.assertEqual(diff(), text)
                    if field == 'body_mass':
                        with self.assertRaisesRegex(ValueError, 'is not the part of the planner .part_S15.: body mass'): self.source = 'S13'; self.judge()
                finally: a[k] = old
        self.assertEqual(diff(), ''); del self.source; b = m.body('part_S15').id; i = next(k for k in range(m.ngeom) if m.geom_bodyid[k] == b and m.geom_dataid[k] >= 0); self.assertEqual(m.geom_dataid[g[0]], m.geom_dataid[i])       # both use the same meshes: a point cannot differ in one of them only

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
