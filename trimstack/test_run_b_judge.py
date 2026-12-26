"""Evaluation of a run B on made-up records: one good run and one planted fault per criterion. Kinematics only, the robot stands away from the racks and
the "full depth" is where the part of the made-up run ends. Needs TRIM_ROOT. Run: python -B -m trimstack.test_run_b_judge"""
import contextlib
import copy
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
from .run_b_live import HOLD_SAID

ROOT = os.environ.get('TRIM_ROOT')
M = mj.MjModel.from_xml_path(os.path.join(ROOT, 'g1_free.xml')) if ROOT else None


def part_points():
    b = M.body('part_S15').id; out = []
    for g in range(M.ngeom):
        if M.geom_bodyid[g] == b and M.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
            k = M.geom_dataid[g]; out.append(M.mesh_vert[M.mesh_vertadr[k]:M.mesh_vertadr[k] + M.mesh_vertnum[k]] @ Rot.from_quat(M.geom_quat[g][[1, 2, 3, 0]]).as_matrix().T + M.geom_pos[g])
    return np.vstack(out)


LEG1_AT = 2.                    # start of leg 1 in the made-up record


def once(real):
    """nearest_own of the judge, but the result for exactly the same places of all shapes (every bit) and the same tool is kept. The tool is kept with it, so that no other one can get its number."""
    kept = {}
    def nearest(links, d):
        k = id(links), hashlib.sha256(d.geom_xpos.tobytes() + d.geom_xmat.tobytes()).digest()
        if k not in kept: kept[k] = links, real(links, d)
        return dict(kept[k][1])
    nearest.real, nearest.kept = real, kept; return nearest


# The log of run B when the run ended before its driver made a step, as the mission test of the grip watch leaves it (test_grip_watch_mission, cases posture and first_stand, 25 Dec); the end text after a leg that failed is made from the text of the carry
NO_STEP = dict(events=[], jobs=[], played=[], rest_fits=[], estimates=[], wrist_pictures=[], moved_before_row_0=[], errors=[], takeover_law=None, takeover_late='', first_estimate=None, row_check=None, stage1_start=None, rest_record=None, fingers=None, refused_in=None)
EARLY = {n: ('refused', 'opposed finger load lost at %s (effort 0.000 Nm, below 0.045 for 0.065 s)' % at, end and 'FAILED: run B refused by name: opposed finger load lost at %s (effort 0.000 Nm, below 0.045 for 0.065 s)' % at) for n, at, end in
         (('part lost in the posture phase', '18.487 s in the carry posture', True), ('part lost in the first stand', '19.887 s in the walk', True), ('part lost in the posture phase, no end in the record of the run', '18.487 s in the carry posture', ''))}
EARLY['a leg of the walk failed'] = ('wait_gate', '', 'carry ended: carry failed: range floor reached')


@unittest.skipIf(M is None, 'TRIM_ROOT unset')
class Judge(unittest.TestCase):
    ADR = None if M is None else [M.joint(n).qposadr[0] for n in J.PATH]
    HOLD = np.array([-.3, -.3, 0., .6, 0., 0., 0., 0.])

    balance = {}                       # further entries of the log beside run_b: dict(balance=...)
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
            if fault in self.FILM_LATE: q[free + 3:free + 7] = self.turned_since(self.FILM_LATE[fault], t).as_quat()[[3, 0, 1, 2]]
            if fault == 'body turns in the last film row only' and t == ts[-1]: q[free + 3:free + 7] = Rot.from_euler('z', .6, degrees=True).as_quat()[[3, 0, 1, 2]]
            if fault == 'body turns' and late: q[free + 3:free + 7] = Rot.from_euler('z', .6, degrees=True).as_quat()[[3, 0, 1, 2]]
            d.qpos[:] = q; mj.mj_kinematics(M, d); H, r = d.xmat[w].reshape(3, 3), rel.copy()
            if fault == 'part slips' and t > 1.: r[0] += .004 * (t - 1.)
            if fault == 'part slips slowly' and t > 1.: r[0] += .001 * (t - 1.)
            if fault == 'part comes closer to the wrist' and t > 1.: r[0] -= .001 * (t - 1.)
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
        live = dict(state='done', end_kind=None, errors=[], rest_fits=[] if fault == 'no times of the head pictures' else [[0., .03]], takeover_law=None if fault == 'no time of the take-over law' else [0., .5, .6 if fault == 'take-over law too long' else .2], processors=[0, 1], late='refuse', waits=dict(picture_after_s=1., stop_picture_after_s=.5), fingers=None, takeover_late='wall 0.8 s' if fault == 'leg law late' else '', events=[[0., 'rest'], [1., 'stage1'], [2., 'entry'], [2.5, 'done']], played=[dict(seg='stage1', t0=1., t=t_rows.tolist(), q=q_rows.tolist())] + [dict(seg=n, t0=a, t=[round(.01 * k, 6) for k in range(b + 1)], q=[q_rows[-1].tolist()] * (b + 1), t_to_stop_s=1. + .01 * b + .006) for n, a, b in (('leg1', 2., 40), ('leg2', 2.5, 50))],      # planned end 6 ms after the last row, as in the real logs
                    wrist_pictures=[dict(picture='later', t_picture=3.002, error='made up')],      # 1.002 s after the end of stage 1; in this record leg 1 has started before, in a real run not
                    estimates=[dict(leg=1, t_picture=1., t=1.5, W=W.tolist()), dict(leg=2, t_picture=4., t=4., W=W.tolist())],      # the second one at the end, so that the drift after the first is seen for 3 s
                    slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1000, CORRECT_LEG2_TICKS=1000), numpy_huge_pages=False, nice=5, jobs=[dict(name=n, t_start=20. * k, wall_s=.9, slot_s=self.SLOT[n], late=fault == 'late', load=30. + k, free_gb=40. - k) for k, n in enumerate(J.JOBS)], row_check=dict(part_wall=23.11, part_shelf=29.68, part_other_rack=19.43), rest_at_stop=None)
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
        audit = dict(stop='run B: end of leg 2 reached, 1.0 s standstill complete; ' + HOLD_SAID, carry=dict(faults=dict(part_rack=0, part_floor=0, robot_rack=0, robot_part_other=0, left_arm=0), lost_part=fault == 'lost', fall=fault == 'fall'))
        audit.update(solver_warnings=0, neighbor_drift_mm=.1, sim_seconds=round((self.state_end + 3) / 1e3, 3)); audit['carry']['ticks'] = self.state_end + 3 + 1500      # the carry starts 1.5 s before the take-over, as in the four recorded runs
        if fault in self.END: self.END[fault](audit)
        if fault == 'film rows missing before the take-over': live['events'][0][0] = .5
        phases = [dict(t=-9., phase='close'), dict(t=-1.5, phase='Carry posture'), dict(t=0., phase='Carry walk')]
        if fault == 'start of the carry left out': phases = phases[:1]
        if fault == 'start of the carry: no number': phases[1]['t'] = None
        if fault == 'start of the carry 3 ms later': phases[1]['t'] = -1.497
        if fault.startswith('the carry starts at '): phases[1]['t'] = float(fault.split()[4]); audit['carry']['ticks'] = round((audit['sim_seconds'] - phases[1]['t']) * 1000)      # the count fits
        if fault.startswith('the run ends earlier by '): n = int(fault.split()[5]); audit['sim_seconds'] = round(audit['sim_seconds'] - n / 1e3, 6); audit['carry']['ticks'] -= n      # end of the run and count, both too small
        if fault != 'no phases of the engine':
            with open(os.path.join(folder, 'state.json'), 'w') as f: json.dump(dict(events=phases), f)
        if fault == 'solver warning': audit['solver_warnings'] = 1
        if fault == 'solver warnings not recorded': del audit['solver_warnings']
        if fault == 'contacts not counted': audit['carry']['ticks'] = 0
        if fault == 'number of contact steps not recorded': del audit['carry']['ticks']
        if fault.startswith('without rows of '): live['played'] = [dict(x, t=[], q=[]) if x['seg'] == fault[16:] else x for x in live['played']]
        if fault.startswith('without estimate '): live['estimates'] = [e for e in live['estimates'] if e['leg'] != int(fault[-1])]
        if fault.startswith('without calculation '): live['jobs'] = [j for j in live['jobs'] if j['name'] != fault[20:]]
        if fault == 'over its slot, not marked': live['jobs'][3]['wall_s'] = 6.01
        if fault == 'together over the slot':
            for j in [j for j in live['jobs'] if j['name'] != J.REST_JOB][1:4]: j.update(t_start=20., wall_s=3.)      # each one inside its 6 s
        if fault == 'no computing time': live['jobs'][3]['wall_s'] = None
        if fault == 'touch': audit['carry']['faults']['robot_rack'] = 1
        if fault == 'refused at once': live.update(state='refused', events=[[0., 'refused']], played=[], estimates=[]); audit['stop'] = 'FAILED: run B refused by name: x'
        if fault == 'no record': live = dict(error='record not written: x')
        if fault == 'mark': live['late'] = 'mark'
        if fault == 'refused': live['state'], audit['stop'] = 'refused', 'run B stopped by name in the slot; %s (at the 0.20 m stop): x' % HOLD_SAID
        if fault == 'driver error': live['state'], audit['stop'] = 'refused', 'FAILED: run B refused by name: driver error in state entry: x'
        if fault == 'no end': audit['stop'] = 'Trial timeout'
        if fault == 'placing path': audit['stop'] = 'FAILED: run B stopped: the placing path of the carry has started (x) at 50.000 s'
        if fault == 'text of a refusal': audit['stop'] = 'FAILED: run B refused by name: x'
        if fault == 'state refused, text done': live['state'] = 'refused'
        if fault in ('error without a type', 'alarm of the guard'): live['state'], audit['stop'] = 'refused', 'FAILED: run B refused by name: stage 1: rows invalid'
        if fault.startswith('error: '): live['state'], audit['stop'] = 'refused', 'FAILED: run B refused by name: ' + fault[7:]
        if fault == 'picture 10 mm wrong': live['estimates'][0]['W'] = (np.array(live['estimates'][0]['W']) + 1e-2 * np.outer(np.r_[H.T @ [0, 1, 0], 0], [0, 0, 0, 1])).tolist()
        if fault == 'short standstill': live['played'][-1]['t0'] = live['events'][-1][0] = 2.7                                # leg 2 ends 0.8 s before the end of the record
        if live.get('state') == 'refused': live['end_kind'] = 'error' if fault == 'error without a type' else 'alarm' if fault == 'alarm of the guard' else 'rule'
        if fault == 'kind of the end not recorded': del live['end_kind']
        if fault in self.NO_VALUE: self.NO_VALUE[fault](live, audit['carry'])
        if fault in EARLY:                                                                                                    # the end text of the run stands beside the carry
            audit.pop('stop'); audit.update(dict(stop=EARLY[fault][2]) if EARLY[fault][2] else {})
        if fault == 'target is no number': live['played'][0]['q'][50][3] = float('nan')      # stage 1, 0.5 s after its start
        if fault == 'no number before the take-over': live['events'][0][0] = .25
        if fault == 'rule and done': live['end_kind'] = 'rule'
        if fault in self.FILM_LATE: live['events'][0][0] = self.FILM_LATE[fault][0]
        tick = live['events'][0][0] if live.get('events') and fault != 'no tick in the log' else None; live['events'] = live['events'][1:] if fault == 'event of the take-over left out' else live.get('events'); self.attitudes(folder, ts, np.array(out)[:, free + 3:free + 7][:, [1, 2, 3, 0]], fault)
        if self.stop is not None: audit['stop'] = self.stop
        for name, x in (('config.json', dict(transfer=order, slot=self.says.get('config', self.source))), ('order.json', dict(order=dict(source=self.says.get('order', self.source), destination=order))), ('audit.json', audit), ('insert_log.json', {} if fault == 'other run' else dict(run_b=live, **({} if tick is None else dict(first_step=dict(t=tick + .001 * (fault == 'tick 1 ms after the event'))))))):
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
        if fault == 'film rows missing before the take-over': keep[1:5] = False
        if fault == 'the last film row is missing': keep[-1] = False
        if fault == 'a row without its time': ts[23] = np.nan
        if fault in self.NO_NUMBER: k, col = self.NO_NUMBER[fault]; out[k, dict(joint=self.ADR[3], foot=M.joint('left_knee_joint').qposadr[0], part=pa + 2)[col]] = np.nan
        np.savez(os.path.join(folder, 'trajectory.npz'), qpos=out[keep], time=ts[keep])

    # Take-over between two film rows: (tick [s], turn in the first 20 ms after it [deg], turn from then to the end [deg]). The film rows are 0.1 s apart, the next one is at 0.3 s
    FILM_LATE = {'turn right after the take-over, film 20 ms late': (.280, .3, .3), 'turn right after the take-over, film 39 ms late': (.261, .3, .3), 'smaller turn right after the take-over, film 20 ms late': (.280, .2, .25), 'smaller turn right after the take-over, film 39 ms late': (.261, .2, .25)}
    BAD_RECORD = {'no 1 kHz record': 'not readable: FileNotFoundError', 'gap in the 1 kHz record': 'without a gap', '1 kHz record ends early': 'without a gap', '1 kHz record starts late': 'without a gap', 'attitude is no number': 'values that are no attitudes', '1 kHz record of another run': 'not the same run or not the same clock', 'no tick in the log': 'names no tick', '1 kHz record ends 3 ms before the last film row': 'without a gap', 'tick 1 ms after the event': 'two moments of the take-over: tick at 0.001 s, event at 0.000 s'}
    state_end = 3998      # last state of the 1 kHz record [ms], the last film row is at 4.000 s: the program writes the record inside the tick that ends the run, which is a film tick here

    # End of the run and count of the contact steps, both in audit.json
    END = {'end of the run left out': lambda a: a.pop('sim_seconds'), 'end of the run: None': lambda a: a.update(sim_seconds=None), 'end of the run: no number': lambda a: a.update(sim_seconds=float('nan')), 'end of the run 1 s after the film': lambda a: a.update(sim_seconds=a['sim_seconds'] + 1.),
           'end of the run before the last film row': lambda a: a.update(sim_seconds=3.95), 'one contact step': lambda a: a['carry'].update(ticks=1), **{'contact steps: %+d' % n: (lambda n: lambda a: a['carry'].update(ticks=a['carry']['ticks'] + n))(n) for n in (-1501, -5, -1, 1)},
           'touch, and one contact step': lambda a: (a['carry']['faults'].update(robot_rack=1), a['carry'].update(ticks=1))}

    @staticmethod
    def turned_since(case, t):
        tick, early, later = case; return Rot.from_rotvec(np.multiply.outer(np.radians(np.interp(t, [tick, tick + .02, 4.], [0., early, early + later])), [0., 0., 1.]))      # t: one time or many

    def attitudes(self, folder, ts, film, fault):
        """insert_inputs.npz as the policy process writes it: 1 kHz, w x y z, the row with the label s holds the state at s - 1 ms, the last one that of state_end."""
        from scipy.spatial.transform import Slerp
        if fault == 'body turns in the last film row only': film = np.vstack([film[:-1], film[-2]])
        s = np.arange((3997 if fault == '1 kHz record ends 3 ms before the last film row' else self.state_end) + 1) / 1e3; A = (self.turned_since(self.FILM_LATE[fault], s) if fault in self.FILM_LATE else Slerp(ts, Rot.from_quat(film))(np.minimum(s, ts[-1]))).as_quat(); keep = np.ones(len(s), bool)      # after the last film row the body stays as it is there
        if fault.startswith('body turns by 1 deg in the last row but one'): A[-2] = (Rot.from_euler('z', 1., degrees=True) * Rot.from_quat(A[-2])).as_quat()
        if fault.endswith(' rows of the 1 kHz record are missing'): keep[-int(fault.split()[-9]):] = False
        if fault == '1 kHz record of another run': A[2000:] = (Rot.from_euler('x', .01, degrees=True) * Rot.from_quat(A[2000:])).as_quat()
        if fault == 'attitude is no number': A[1500] = np.nan
        if fault == 'gap in the 1 kHz record': keep[2205] = False
        if fault == '1 kHz record ends early': keep[3990:] = False
        if fault == '1 kHz record starts late': keep[:5] = False
        if fault != 'no 1 kHz record': np.savez(os.path.join(folder, 'insert_inputs.npz'), t=s[keep, None] + 1e-3, attitude=A[keep][:, [3, 0, 1, 2]])

    def judge(self, fault='', order='D01'):
        with tempfile.TemporaryDirectory() as folder:
            self.record(folder, fault, order)
            if self.drift is None: return J.judge(folder)                       # a log as up to r2: no numbers of the drift rule
            f = os.path.join(folder, 'insert_log.json'); x = json.load(open(f)); x['run_b'].update({k: v for k, v in dict(dict(drift_rule=self.drift or None, part_limit_mm=1., rack_check=dict(setting='log'), goal_choice=dict(body=True, lift_mm=6.), waist_law='diff', rest_rules=dict(height='legs', still=True, wait_s=5.), cap_s=90.), **self.logged).items() if v is not None}); x.update(self.balance)
            for k in [k for k, v in self.logged.items() if v is None]: x['run_b'].pop(k, None)      # a log that does not name it
            self.as_the_settings(x['run_b'])
            with open(f, 'w') as g: json.dump(x, g)
            if self.registration is not None:
                with open(os.path.join(folder, 'registration.txt'), 'w') as g: g.write(self.registration)
            return J.judge(folder, None if self.registration is None else os.path.join(folder, 'registration.txt'))

    # Slots [s] of the made-up record, written down by hand from the runs r2, m1 and f1 (all but the take-over law, 0.5 s)
    SLOT = {'dock wrist estimate': 3.5, 'rest pose (all head pictures so far)': .1, 'stage 1 row check': 6., 'nominal plan': 6., 'leg law table of stage 1': 6., 'leg law table of the legs': 6., 'wrist estimate, picture 1': 1., 'correction, leg 1': 1., 'wrist estimate, picture 2': 1., 'correction, leg 2': 1.}

    @staticmethod
    def as_the_settings(L):
        """The calculations of a made-up log get the slots that its settings name, as the driver would give them."""
        s, b, late = L.get('slots') or {}, L.get('before_stage1_s'), (L.get('late_picture') or {}).get('setting')
        for j in L.get('jobs', []):
            if j['name'] == 'correction, leg 1' and 'CORRECT_TICKS' in s: j['slot_s'] = s['CORRECT_TICKS'] / 1000.
            if j['name'] == 'correction, leg 2' and 'CORRECT_LEG2_TICKS' in s: j['slot_s'] = s['CORRECT_LEG2_TICKS'] / 1000.
            if j['name'] in ('nominal plan', 'leg law table of stage 1', 'stage 1 row check') and isinstance(b, float): j['slot_s'] = b
            if j['name'] == 'stage 1 row check' and isinstance(late, dict): j['slot_s'] = late['check_s']
        for x in L.get('played', []):                                                      # the time to the stop counts from the start of the slot
            k = dict(leg1='CORRECT_TICKS', leg2='CORRECT_LEG2_TICKS').get(x['seg'])
            if k in s and x['t']: x['t_to_stop_s'] = s[k] / 1000. + x['t'][-1] + .006
        for x in L.get('wrist_pictures') or []: x['t_picture'] = 2.002 + (L.get('waits') or {}).get('picture_after_s', 1.)      # stage 1 ends at 2 s

    drift = registration = stop = None; logged = {}      # stop: another end text than that of the made-up record
    NO_NUMBER = {'no number in an arm joint': (23, 'joint'), 'no number in a leg joint': (23, 'foot'), 'no number in the part': (30, 'part'), 'no number before the take-over': (1, 'joint'), 'no number in the last row': (40, 'part')}      # row and column of trajectory.npz

    # A value of the log (L) or of the audit (A) that is missing or no number. leg(L, name): the played part of the path; est(L, n): the estimate of leg n
    leg, est = staticmethod(lambda L, n: next(x for x in L['played'] if x['seg'] == n)), staticmethod(lambda L, n: next(x for x in L['estimates'] if x['leg'] == n))
    NO_VALUE = {
        'part lost: None': lambda L, A: A.update(lost_part=None), 'part lost: left out': lambda L, A: A.pop('lost_part'), 'part lost: 0': lambda L, A: A.update(lost_part=0), 'fall: None': lambda L, A: A.update(fall=None), 'fall: left out': lambda L, A: A.pop('fall'),
        'no contact counts': lambda L, A: A.update(faults={}), 'contact counts: None': lambda L, A: A.update(faults=None), **{'contact count left out: ' + n: (lambda n: lambda L, A: A['faults'].pop(n))(n) for n in J.CONTACTS}, 'contact count: no number': lambda L, A: A['faults'].update(part_rack=float('nan')),
        'contact steps: no number': lambda L, A: A.update(ticks=float('nan')), 'touch, and lost not recorded': lambda L, A: (A['faults'].update(robot_rack=1), A.update(lost_part=None)), 'a sixth count that is not 0': lambda L, A: A['faults'].update(something=2),
        **{'start of %s: no number' % n: (lambda n: lambda L, A: Judge.leg(L, n).update(t0=float('nan')))(n) for n in J.SEGMENTS}, 'time of a row: no number': lambda L, A: Judge.leg(L, 'leg1')['t'].__setitem__(-1, float('nan')),
        'pose of picture 1: no number': lambda L, A: Judge.est(L, 1)['W'][0].__setitem__(3, float('nan')), 'pose of picture 2: no number': lambda L, A: Judge.est(L, 2)['W'][0].__setitem__(3, float('nan')), 'time of picture 2: no number': lambda L, A: Judge.est(L, 2).update(t_picture=float('nan')),
        'late: None': lambda L, A: L['jobs'][3].update(late=None), 'late: left out': lambda L, A: L['jobs'][3].pop('late'), 'take-over late: None': lambda L, A: L.update(takeover_late=None), 'take-over late: left out': lambda L, A: L.pop('takeover_late'),
        'row check: part_wall no number': lambda L, A: L['row_check'].update(part_wall=float('nan')), 'row check: part_shelf no number': lambda L, A: L['row_check'].update(part_shelf=float('nan')), 'row check: part_wall None': lambda L, A: L['row_check'].update(part_wall=None),
        'turn: no number': lambda L, A: L.update(turn=float('nan'), held_part='part_S15'), 'turn: angle no number': lambda L, A: L.update(turn=dict(J.TURN_UP_TO_F1, deg=[2.7, float('nan')]), held_part='part_S15'),
        'first estimate: no number': lambda L, A: L['first_estimate'][0].__setitem__(3, float('nan')),
        **{'errors: %s' % n: (lambda v: lambda L, A: L.update(errors=v))(v) for n, v in (('None', None), ('a text', ''), ('a table', {}), ('0', 0), ('no number', float('nan')))}, 'refused, nothing calculated': lambda L, A: (L.update(jobs=[], played=[], estimates=[], events=[[0., 'rest'], [.5, 'refused', 'x']], state='refused', end_kind='rule')),
        **{'picture %d %s' % (n, k): (lambda n, v: lambda L, A: Judge.est(L, n).update(t_picture=v))(n, v) for n in (1, 2) for k, v in (('after the end of the film', 1000.), ('before the film', -5.))},
        **{'first picture %s' % k: (lambda v: lambda L, A: L['jobs'][0].update(t_start=v))(v) for k, v in (('after the end of the film', 1000.), ('before the film', -5.), ('without a time', float('nan')))},
        'settings not recorded, newer log': lambda L, A: L.update(leg_load='1', held_part='part_S15'), 'left arm term: null': lambda L, A: L.update(left_arm_term=None, leg_law=None, held_part='part_S15'), 'left arm term, law says nothing': lambda L, A: L.update(left_arm_term=True, leg_law=None, held_part='part_S15'),
        'arm far off in leg1, start of leg2: no number': lambda L, A: (Judge.leg(L, 'leg1').update(q=(np.array(Judge.leg(L, 'leg1')['q']) + .2).tolist()), Judge.leg(L, 'leg2').update(t0=float('nan'))),
        'small range checked, start of leg1: no number': lambda L, A: (L.update(turn=dict(J.TURN_UP_TO_F1, deg=[.1, .2]), held_part='part_S15'), Judge.leg(L, 'leg1').update(t0=float('nan'))),
        'head picture without a time': lambda L, A: L.update(rest_fits=[[None, .03]]), 'head pictures: None': lambda L, A: L.update(rest_fits=None), 'take-over law: a null in it': lambda L, A: L.update(takeover_law=[0., None, .2]), 'slot of a calculation: no number': lambda L, A: L['jobs'][3].update(slot_s=float('nan')), 'row check: empty': lambda L, A: L.update(row_check={}), 'take-over law: no number': lambda L, A: L.update(takeover_law=[0., .5, float('nan')]),
        **{'%s starts at %s s' % (n, s): (lambda n, s: lambda L, A: Judge.leg(L, n).update(t0=s))(n, s) for n, s in (('stage1', 1000.), ('stage1', 1.95), ('stage1', -5.), ('stage1', 1.002), ('leg1', 1000.), ('leg1', 2.2), ('leg2', 1000.), ('leg2', 3.4))},
        **{'%s and its event at %s s' % (n, s): (lambda n, s, k: lambda L, A: (Judge.leg(L, n).update(t0=s), L['events'][k].__setitem__(0, s)))(n, s, k) for n, s, k in (('leg2', 1.9, 3), ('leg1', 1., 2), ('stage1', 2.2, 1), ('leg2', 1000., 3))},
        **{'event of %s left out' % n: (lambda k: lambda L, A: L['events'].pop(k))(k) for n, k in (('stage1', 1), ('leg1', 2), ('leg2', 3))}, 'leg1 twice': lambda L, A: L['played'].insert(1, dict(Judge.leg(L, 'leg1'), t0=1.5)), 'a part with an unknown name': lambda L, A: L['played'].append(dict(Judge.leg(L, 'leg2'), seg='leg3')),
        **{n: (lambda s: lambda L, A: L.update(state='refused', end_kind='rule', events=L['events'][:3] + [[s, 'refused', 'x']], played=L['played'][:1]))(s) for n, s in (('refused, leg1 has no rows', 3.), ('refused in the tick in which leg1 starts', 2.), ('refused one tick after leg1 starts', 2.001))}, 'no event of the driver': lambda L, A: L.update(events=[]), 'events not recorded': lambda L, A: L.pop('events'),
        **{n: (lambda state, why, stop: lambda L, A: L.update(NO_STEP, state=state, end_kind='rule' if why else None, reason=why))(*x) for n, x in EARLY.items()},
        **{'refused, time of the event of leg1 %s, no rows' % x: (lambda x: lambda L, A: L.update(state='refused', end_kind='rule', events=L['events'][:2] + [[x, *L['events'][2][1:]], [3., 'refused', 'x']], played=L['played'][:1]))(x) for x in (float('nan'), None)},
        'slot 1000 s': lambda L, A: L['jobs'][3].update(slot_s=1000., wall_s=500.), 'slot 1000 s, computing time 1001 s': lambda L, A: L['jobs'][3].update(slot_s=1000., wall_s=1001.), 'slot not recorded': lambda L, A: L['jobs'][3].pop('slot_s'), 'slot not recorded, computing time 7 s': lambda L, A: (L['jobs'][3].pop('slot_s'), L['jobs'][3].update(wall_s=7.)), 'slot 0.4 ms longer': lambda L, A: L['jobs'][3].update(slot_s=6.0004), 'slot of two numbers': lambda L, A: L['jobs'][3].update(slot_s=[6., 6.]), 'slot nan': lambda L, A: L['jobs'][3].update(slot_s=float('nan')), 'slot true': lambda L, A: L['jobs'][3].update(slot_s=True), 'take-over law with two numbers': lambda L, A: L.update(takeover_law=[0., .5]),
        'slot setting nan, slot nan': lambda L, A: (L['slots'].update(CORRECT_TICKS=float('nan')), next(j for j in L['jobs'] if j['name'] == 'correction, leg 1').update(slot_s=float('nan'))), 'slot of the take-over law 5 s': lambda L, A: L.update(takeover_law=[0., 5., .2]),
        'unknown calculation': lambda L, A: L['jobs'].append(dict(L['jobs'][3], name='something new', t_start=900., slot_s=1.)), 'unknown calculation without a slot': lambda L, A: L['jobs'].append({k: v for k, v in dict(L['jobs'][3], name='something new', t_start=900.).items() if k != 'slot_s'}), 'slot setting left out': lambda L, A: L['slots'].pop('CORRECT_TICKS'),
        **{'movement refuse, ' + n: (lambda more: lambda L, A: (L.update(grip_moved=dict(setting='refuse'), held_part='part_S15', first_estimate=np.eye(4).tolist(), late_picture=dict(setting=dict(check_s=2.5, shift_mm=5., turn_deg=6.), t_picture=0., W=np.eye(4).tolist())), next(j for j in L['jobs'] if j['name'] == 'stage 1 row check').update(slot_s=2.5), L['jobs'].extend(dict(L['jobs'][3], name=n, t_start=t, slot_s=s) for n, t, s in [('wrist estimate, late picture', 800., 1.)] + [(J.ROOM_JOB, 900., s) for s in more])))(more) for n, more in (('distance to the hand calculated', [2.5]), ('distance to the hand in 6 s', [6.]), ('no distance to the hand', []))},
        'computing time 0': lambda L, A: L['jobs'][3].update(wall_s=0.), 'computing time of a head picture 0': lambda L, A: L.update(rest_fits=[[0., .03], [.1, 0.]]), 'computing time of the take-over law 0': lambda L, A: L.update(takeover_law=[0., .5, 0.]), 'all computing times 0': lambda L, A: ([j.update(wall_s=0.) for j in L['jobs']], L.update(rest_fits=[[0., 0.]], takeover_law=[0., .5, 0.])),
        **{'late picture, its times: ' + n: (lambda name, slot: lambda L, A: L.update(late_picture=dict(setting='off', times=[dict(name='nominal plan', slot_s=6.), dict(name=name, slot_s=slot)]), held_part='part_S15'))(*x) for n, x in {'good': ('dock wrist estimate', 3.5), 'slot 9 s': ('dock wrist estimate', 9.), 'no slot': ('dock wrist estimate', None), 'unknown name': ('something new', 1.)}.items()},
        **{'late picture, its times: ' + n: (lambda check: lambda L, A: (next(j for j in L['jobs'] if j['name'] == 'stage 1 row check').update(slot_s=2.5), L['jobs'].append(dict(L['jobs'][3], name='wrist estimate, late picture', t_start=800., slot_s=1.)), L.update(held_part='part_S15', first_estimate=np.eye(4).tolist(), late_picture=dict(setting=dict(check_s=2.5, shift_mm=5., turn_deg=6.), t_picture=0., W=np.eye(4).tolist(),
            times=[dict(name=m, slot_s=x) for m, x in (('nominal plan', 6.), ('leg law table of stage 1', 6.), ('wrist estimate, late picture', 1.), ('stage 1 row check', check))]))))(check) for n, check in (('as the driver writes them', 2.5), ('row check 6 s', 6.))},
        'computing time below 0': lambda L, A: L['jobs'][3].update(wall_s=-1.), 'computing time of a head picture below 0': lambda L, A: L.update(rest_fits=[[0., -.03]]), 'computing time of the take-over law below 0': lambda L, A: L.update(takeover_law=[0., .5, -.2]),
        'body turns, start of leg1: no number': lambda L, A: (Judge.leg(L, 'leg1').update(t0=float('nan')), L.update(end_kind='rule'))}

    @classmethod
    def setUpClass(cls):
        """Good run: "full depth" is where its part ends, and the place in the slot is taken as good (it has tests of its own)."""
        cls.enterClassContext(mock.patch.object(J, 'ROW_GAP_S', .1001))                       # the made-up record has ten rows per second
        cls.enterClassContext(mock.patch.object(J, 'nearest_own', once(J.nearest_own)))
        with mock.patch.object(J, 'FULL', 9.): cls.full = cls().judge()['front_depth_end_mm'] / 1e3
        cls.first = cls().at_the_end(); cls.good = copy.deepcopy(cls.first)
        cls.good_text = json.dumps(cls.first, sort_keys=True, default=str)

    def tearDown(self):
        now = json.dumps(self.good, sort_keys=True, default=str); type(self).good = copy.deepcopy(self.first)      # every test starts with a fresh copy: only the one that made a change is named, also when two tests make the same one
        self.assertEqual(now, self.good_text, 'this test has changed the result that all tests share')

    def at_the_end(self, fault='', stop=None):
        with mock.patch.object(J, 'FULL', self.full), mock.patch.object(J, 'slot_walls', return_value=dict(open=None)), mock.patch.object(J, 'place', return_value=dict(open=9.)), mock.patch.object(type(self), 'stop', stop):
            return self.judge(fault)

    def breaks(self, number, *faults):
        """Each planted fault breaks this criterion, and with it the whole run."""
        for fault in faults:
            with self.subTest(fault):
                r = self.at_the_end(fault); self.assertIn(number, [int(k.split()[0]) for k, v in r['criteria'].items() if not v]); self.assertFalse(r['all'])

    def test_good_run(self):
        self.fine(self.good); self.passes()
        self.assertLess(self.good['pictures'][0]['error_of_the_estimate_mm'], .01); self.assertLess(self.good['follow_mm'], .01)
        n = len(J.JOBS) - 1; self.assertEqual(self.good['computer'], dict(largest_load=30. + n, least_free_gb=40. - n, numpy_huge_pages=False, nice=5))

    def test_kept_distances_are_the_calculated_ones(self):
        """The good run once more with the function of the judge itself: the same result in every entry. Another posture is calculated anew."""
        n = len(J.nearest_own.kept); self.assertGreater(n, 10); again = self.at_the_end(); self.assertEqual(len(J.nearest_own.kept), n)      # nothing calculated twice
        with mock.patch.object(J, 'nearest_own', J.nearest_own.real): real = self.at_the_end()
        self.assertEqual(json.dumps(real, sort_keys=True, default=str), json.dumps(again, sort_keys=True, default=str)); self.at_the_end('part slips slowly'); self.assertGreater(len(J.nearest_own.kept), n)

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
    def test_2_every_value_has_to_be_there(self):
        """Lost part, fall, the five contact counts by name and the number of steps: one that is missing or no number is NO WORD and the line says which one. What is recorded and broken stays NOT PASSED. The other nine keep their word."""
        name = next(k for k in self.good['criteria'] if k.startswith('2 ')); rest = {k: v for k, v in self.good['criteria'].items() if k not in (name, self.ZERO)}
        cases = {'part lost: None': 'lost_part', 'part lost: left out': 'lost_part', 'part lost: 0': 'lost_part', 'fall: None': 'fall', 'fall: left out': 'fall', 'no contact counts': ', '.join(J.CONTACTS), 'contact counts: None': ', '.join(J.CONTACTS), 'contact count: no number': 'part_rack', 'contact steps: no number': 'contact_steps', **{'contact count left out: ' + n: n for n in J.CONTACTS}}
        for fault, what in cases.items():
            with self.subTest(fault):
                r = self.at_the_end(fault); self.assertIs(r['criteria'][name], None); self.assertIs(r['all'], False); self.assertEqual(r['no_word'], {name: 'NOT RECORDED: ' + what}); self.assertEqual(r['first_missing'], '2: NOT RECORDED: ' + what); self.assertEqual({k: v for k, v in r['criteria'].items() if k != name}, rest)
                y = self.printed(r); self.assertEqual(self.code, 1); self.assertTrue([z for z in y if z.startswith(name) and z.endswith('NO WORD (so the run has not passed): NOT RECORDED: ' + what)]); held = 'NOT RECORDED' if what == 'lost_part' else 'yes'; self.assertEqual(sum(z.startswith('part held to the end: %s. ' % held) for z in y), 1)
        for fault in ('touch, and lost not recorded', 'a sixth count that is not 0'): r = self.at_the_end(fault); self.assertIs(r['criteria'][name], False, fault); self.assertEqual(r['no_word'], {})

    def test_2_every_step_was_counted(self):
        """The engine counts once per step from the start of the carry on: the count has to be exactly that time. Otherwise nobody looked at some of the steps, or the count is not of this run: NO WORD. The end of the run has to be in the record and to fit the film; criterion 6 needs it, too."""
        two, six = (next(k for k in self.good['criteria'] if k.startswith(n)) for n in ('2 ', '6 ')); self.assertEqual((self.good['contact_steps'], self.good['carry_from_s']), (5501, -1.5))
        few = 'contacts counted at %d steps, the time from the start of the carry at -1.500 s to the end of the run at 4.001 s has 5501'; apart = 'end of the run at %.3f s (sim_seconds), last film row at 4.000 s: the film does not reach the end of this run'; no = 'NOT RECORDED: start of the carry (state.json)'
        for fault, why in {'one contact step': {2: few % 1}, 'contacts not counted': {2: few % 0}, **{'contact steps: %+d' % n: {2: few % (5501 + n)} for n in (-1501, -5, -1, 1)}, 'start of the carry 3 ms later': {2: (few % 5501).replace('-1.500', '-1.497').replace('has 5501', 'has 5498')}, **dict.fromkeys(('start of the carry left out', 'start of the carry: no number', 'no phases of the engine'), {2: no}),
                           **{'end of the run' + x: dict.fromkeys((2, 6), 'NOT RECORDED: sim_seconds') for x in (' left out', ': None', ': no number')}, 'end of the run 1 s after the film': dict.fromkeys((2, 6), apart % 5.001), 'end of the run before the last film row': dict.fromkeys((2, 6), apart % 3.95)}.items():
            with self.subTest(fault):
                r = self.at_the_end(fault); self.assertIs(r['all'], False); said = {int(k.split()[0]): v for k, v in r['no_word'].items()}; bad = {int(k.split()[0]): v for k, v in r['criteria'].items() if v is not True}; self.assertEqual(said, why); self.assertEqual(bad, {**dict.fromkeys(why), **({3: False} if '1 s after' in fault else {})})
                y = self.printed(r); self.assertEqual(self.code, 1); self.assertIn('FIRST MISSING ENTRY: 2: ' + why[2], y)
        r = self.at_the_end('touch, and one contact step'); self.assertIs(r['criteria'][two], False); self.assertNotIn(two, r['no_word'])
        self.assertEqual([n for n in (1, 27000, 47220, 47225, 47226, 47227) if J.every_step(n, 17.991, 65.217) == ''], [47226])      # the times of run f2, which counted 47226
        self.assertEqual([J.every_step(n, b, e) for n, b, e in ((40572, 17.995, 58.567), (42044, 18.023, 60.067), (39247, 18.023, 57.27))], ['', '', ''])      # f1, m1 and the refused run r2

    def test_4_a_wrong_start_gets_no_word(self):
        """The start of a played part has to be that of the driver's own event, inside the film and in the order stage 1, leg 1, leg 2. Otherwise the wrist is compared with another target or with none: NO WORD on 1 and 4 and on what needs this part (7: leg 2, 10: stage 1 and leg 1)."""
        film = 'start of %s at %.3f s, the film shows 0.000 to 4.000 s'; other = 'start of %s at %.3f s, event "%s" at %.3f s'; gone = 'start of %s at %.3f s, event "%s" NOT RECORDED'; order = 'start of %s at %.3f s, start of %s at %.3f s: not in this order'
        for fault, parts, says in (('stage1 starts at 1000.0 s', ['stage1'], film % ('stage1', 1000.)), ('stage1 starts at -5.0 s', ['stage1'], film % ('stage1', -5.)), ('stage1 starts at 1.95 s', ['stage1'], other % ('stage1', 1.95, 'stage1', 1.)), ('stage1 starts at 1.002 s', ['stage1'], other % ('stage1', 1.002, 'stage1', 1.)), ('leg1 starts at 1000.0 s', ['leg1'], film % ('leg1', 1000.)),
                                   ('leg1 starts at 2.2 s', ['leg1'], other % ('leg1', 2.2, 'entry', 2.)), ('leg2 starts at 1000.0 s', ['leg2'], film % ('leg2', 1000.)), ('leg2 starts at 3.4 s', ['leg2'], other % ('leg2', 3.4, 'done', 2.5)), ('leg2 and its event at 1000.0 s', ['leg2'], film % ('leg2', 1000.)), ('leg2 and its event at 1.9 s', ['leg1', 'leg2'], order % ('leg1', 2., 'leg2', 1.9)),
                                   ('leg1 and its event at 1.0 s', ['stage1', 'leg1'], order % ('stage1', 1., 'leg1', 1.)), ('stage1 and its event at 2.2 s', ['stage1', 'leg1'], order % ('stage1', 2.2, 'leg1', 2.)), ('event of stage1 left out', ['stage1'], gone % ('stage1', 1., 'stage1')), ('event of leg1 left out', ['leg1'], gone % ('leg1', 2., 'entry')), ('event of leg2 left out', ['leg2'], gone % ('leg2', 2.5, 'done')), ('leg1 twice', ['leg1'], 'leg1 is in the log 2 times')):
            with self.subTest(fault):
                r, C, why = self.words(fault); want = {1, 4} | ({7} if 'leg2' in parts else set()) | ({10} if set(parts) & {'stage1', 'leg1'} else set()); self.assertEqual({n for n, v in C.items() if v is None}, want); self.assertTrue(all(v for n, v in C.items() if n not in want), C); self.assertEqual(set(why), want)
                self.assertTrue(why[1].startswith('in the log, but without a usable time or pose: ' + ', '.join(parts) + '; '), why[1]); self.assertIn(says, why[1]); self.assertEqual(r['missing_in_the_record'], [])
        r, C, why = self.words('a part with an unknown name'); self.assertIsNone(C[1]); self.assertIsNone(C[4]); self.assertIn('leg3', why[4]); self.assertIn('start of leg3 at 2.500 s, event "None" NOT RECORDED', why[1])

    def test_4_a_started_part_has_rows(self):
        """The driver's event says that a part of the path was started, the log has no rows of it: nobody can say what the wrist had to do, NO WORD on 4; on 1, too, when the run was refused (one that is done has to have all parts: NOT PASSED). A leg that the driver refuses in the tick of its own event has no rows, rightly."""
        for n in J.SEGMENTS: r, C, why = self.words('without rows of ' + n); self.assertIsNone(C[4]); self.assertIn(n, why[4]); self.assertIs(C[1], False); self.assertEqual(r['missing_in_the_record'], [n])
        says = 'FAILED: run B refused by name: x'; name = {n: next(k for k in self.good['criteria'] if k.startswith('%d ' % n)) for n in (1, 4)}
        for fault in ('refused, leg1 has no rows', 'refused one tick after leg1 starts', 'refused, time of the event of leg1 nan, no rows', 'refused, time of the event of leg1 None, no rows'):
            with self.subTest(fault): r = self.at_the_end(fault, says); self.assertEqual([r['criteria'][name[n]] for n in (1, 4)], [None, None]); self.assertIn('event of leg1 in the log, but no rows of it', r['no_word'][name[1]]); self.assertIn('leg1', r['no_word'][name[4]])
        r = self.at_the_end('refused in the tick in which leg1 starts', says); self.assertEqual([r['criteria'][name[n]] for n in (1, 4)], [True, True]); self.assertEqual(r['no_word'], {})

    def test_1_values_that_are_no_numbers(self):
        """Start of a part of the path, time of a row, time or pose of a picture: NO WORD on criterion 1, the line names it, and nothing is calculated with it. With another fault of the end it is NOT PASSED."""
        name = '1 named end that fits the state, no error of the program'
        for fault, what in {**{'start of %s: no number' % n: n for n in J.SEGMENTS}, 'time of a row: no number': 'leg1', 'pose of picture 1: no number': 'estimate of leg 1', 'pose of picture 2: no number': 'estimate of leg 2', 'time of picture 2: no number': 'estimate of leg 2'}.items():
            with self.subTest(fault):
                r = self.at_the_end(fault); self.assertIs(r['criteria'][name], None); self.assertIs(r['all'], False); self.assertEqual((r['no_word'][name], r['missing_in_the_record']), ('in the log, but without a usable time or pose: ' + what, [])); none = dict(stage1=(1, 4, 10), leg1=(1, 4, 10), leg2=(1, 4, 7)).get(what, (1, 5)); C = {int(k.split()[0]): v for k, v in r['criteria'].items()}
                self.assertEqual({n for n, v in C.items() if v is None}, set(none)); self.assertTrue(all(v for n, v in C.items() if n not in none), C); self.assertEqual({int(k.split()[0]) for k in r['no_word']}, set(none)); json.dumps(r, default=float); y = self.printed(r); self.assertTrue([z for z in y if z.startswith(name) and 'NO WORD' in z]); self.assertEqual(self.code, 1); self.assertEqual(r['first_missing'], what); self.assertIn('FIRST MISSING ENTRY: ' + what, y)
        self.assertIs(self.at_the_end('body turns, start of leg1: no number')['criteria'][name], False)

    def test_no_word_never_adds_up_to_a_pass(self):
        """One criterion after the other without a word, all others passed: the program ends with exit code 1, no line says PASS for it and the last one says ALL False. The result of a complete record names nothing as missing."""
        good = self.with_its_registration(); self.assertEqual((good['first_missing'], good['no_word']), ('', {})); self.assertFalse([z for z in self.printed(good) if 'FIRST MISSING' in z or 'NO WORD' in z]); self.assertEqual(self.code, 0)
        for n in range(0, 11):
            name = next(k for k in good['criteria'] if k.split()[0] == str(n))
            with self.subTest(name):
                C = dict(good['criteria'], **{name: None}); r = dict(good, criteria=C, no_word={name: 'planted'}, all=J.passed(C)); self.assertIs(r['all'], False); y = self.printed(r); self.assertEqual(self.code, 1); self.assertTrue([z for z in y if z.startswith(name) and z.endswith('NO WORD (so the run has not passed): planted')]); self.assertTrue([z for z in y if z.startswith('ALL False')])
        for v in (float('nan'), 1, 1., 'yes', [1]): self.assertIs(J.passed({'1': True, '2': v}), False, v)      # only a yes is a pass
        for v in (float('nan'), 1, 'yes', False, np.bool_(False)): self.assertEqual(J.word(dict(criteria={'1': v}), '1'), 'NOT PASSED')      # the line and the sum use the same check
        self.assertEqual([J.word(dict(criteria={'1': v}, no_word={'1': 'x'}), '1')[:7] for v in (True, np.bool_(True), None)], ['PASS', 'PASS', 'NO WORD'])
        self.assertIs(J.passed({}), False); self.assertIs(J.passed({'1': True}), True); self.assertIs(J.passed({'1': np.bool_(True), '2': None}), False)

    def words(self, fault):
        r = self.at_the_end(fault); self.assertIs(r['all'], False, fault); json.dumps(r, default=float); return r, {int(k.split()[0]): v for k, v in r['criteria'].items()}, {int(k.split()[0]): v for k, v in r['no_word'].items()}

    def test_missing_data_gets_no_word_in_any_criterion(self):
        """One look at every criterion for the same pattern: null, no number, empty, left out. Nothing was measured then, so it says NO WORD and names the entry; every other criterion keeps its word."""
        gone = 'no film row at the time of the picture: '
        for fault, words in {**{'errors: ' + n: {1: 'NOT RECORDED: errors'} for n in ('None', 'a text', 'a table', '0', 'no number')}, 'errors not recorded': {1: 'NOT RECORDED: errors'}, 'picture 1 after the end of the film': {5: gone + 'estimate of leg 1'}, 'picture 2 after the end of the film': {5: gone + 'estimate of leg 2'}, 'picture 1 before the film': {5: gone + 'estimate of leg 1'}, 'picture 2 before the film': {5: gone + 'estimate of leg 2'},
                             'first picture before the film': {10: gone + '-5.0 s'}, 'first picture after the end of the film': {10: gone + '1000.0 s'}}.items():
            with self.subTest(fault):
                r, C, why = self.words(fault); self.assertEqual(why, words); self.assertEqual({n for n, v in C.items() if v is None}, set(words)); self.assertTrue(all(v for n, v in C.items() if n not in words), C); n = next(iter(words)); self.assertEqual(r['first_missing'], '%d: %s' % (n, words[n]))
                y = self.printed(r); self.assertEqual(self.code, 1); self.assertEqual([z for z in y if z.startswith('ALL')], ['ALL False ']); self.assertFalse([z for z in y if J.OUTSIDE in z])      # a criterion without a word is not "outside the range"
        r, C, why = self.words('refused, nothing calculated'); self.assertEqual((C[4], C[8], why[4], why[8]), (None, None, 'no film row with a played target', 'no calculation in the log')); self.assertIs(C[7], False)
        r, C, why = self.words('first picture without a time'); self.assertEqual((C[10], why[10], C[8]), (None, gone + 'nan s', False)); self.assertEqual(r['first_missing'], '10: ' + why[10]); self.assertIn('t_start of ' + J.JOBS[0], r['not_recorded'])
        for fault in ('settings not recorded, newer log', 'left arm term: null', 'left arm term, law says nothing'): r, C, why = self.words(fault); self.assertIs(C[0], False); self.assertEqual(r['invalid'], 'no registration given to the evaluation')      # a log that is younger than the drift rule names the settings; without them the run is not one of the registration, also when none was given
        for fault, number, entry in (('late: left out', 8, 'late of ' + J.JOBS[3]), ('late: None', 8, 'late of ' + J.JOBS[3]), ('take-over late: None', 8, 'takeover_late'), ('no time of the take-over law', 8, 'takeover_law'), ('take-over law: no number', 8, 'takeover_law'), ('no times of the head pictures', 8, 'rest_fits'), ('head picture without a time', 8, 'rest_fits'), ('head pictures: None', 8, 'rest_fits'), ('take-over law: a null in it', 8, 'takeover_law'), ('no computing time', 8, 'wall_s of ' + J.JOBS[3]), ('no row check', 10, 'row_check: part_wall'), ('row check: empty', 10, 'row_check: part_wall'),
                                     ('row check without the header', 10, 'row_check: part_other_rack'), ('no first estimate', 10, 'first_estimate'), ('kind of the end not recorded', 1, 'end_kind'), ('touch, and lost not recorded', 2, 'audit.json: lost_part')):      # a needed entry is missing and the criterion is NOT PASSED: the entry is named, too
            with self.subTest(fault): r, C, why = self.words(fault); self.assertIs(C[number], False); self.assertEqual((r['first_missing'], r['not_recorded'][0]), (entry, entry)); self.assertIn('FIRST MISSING ENTRY: ' + entry, self.printed(r))
        r, C, why = self.words('slot of a calculation: no number'); self.assertIsNone(C[8]); self.assertIn('NO SLOT (nan) in the log, 6 s by setting or program', why[8]); r, C, why = self.words('event of the take-over left out'); self.assertIsNone(C[6]); self.assertIn('two moments of the take-over', why[6])

    def test_what_was_measured_stays_not_passed(self):
        """A part of the record is unusable, but what is left shows a violation already: NOT PASSED and not NO WORD. The other way round nothing is called a violation that was only compared with a part of the path that is missing."""
        r, C, why = self.words('arm far off in leg1, start of leg2: no number'); self.assertIs(C[4], False); self.assertGreater(r['follow_mm'], J.FOLLOW_MM); self.assertNotIn(4, why); self.assertIsNone(C[7])
        r, C, why = self.words('start of leg1: no number'); self.assertIsNone(C[4]); self.assertLess(r['follow_mm'], .01)      # the hand is not where stage 1 ended, but nobody can say that it should be
        r, C, why = self.words('small range checked, start of leg1: no number'); self.assertIs(C[10], False); self.assertNotIn(10, why)
        self.full += .1
        try: r, C, why = self.words('start of leg2: no number'); self.assertIs(C[7], False); self.assertNotIn(7, why)
        finally: del self.full
        with mock.patch.object(J, 'CREEP_R2', (0., -1.)):      # every drift is above this allowance
            r, C, why = self.words('pose of picture 2: no number'); self.assertIs(C[5], False); self.assertNotIn(5, why)
            r, C, why = self.words('time of picture 2: no number'); self.assertIsNone(C[5])      # until when the first picture counted is not known
        W = self.first_log()['estimates'][0]['W']; bad = copy.deepcopy(W); bad[0][3] = float('nan'); two = lambda pose: [dict(leg=1, t_picture=1., t=1.5, W=W), dict(leg=2, t_picture=2., t=2., W=pose)]      # 1 mm/s from 1 s on, allowed 1.5 mm: picture 1 counts until picture 2 at 2 s, also when the pose of picture 2 cannot be used
        with mock.patch.object(type(self), 'drift', dict(a_mm=1.5, b_mm_s=.01, body_mm=[[5., .1, 3.], [.7, .1, .9]], lag_mm=[.6, .1, .8])):
            with mock.patch.object(type(self), 'logged', dict(estimates=two(bad))): r, C, why = self.words('part slips slowly'); self.assertIsNone(C[5]); self.assertEqual(why[5], 'judged without a part of the record that has no usable time or pose: estimate of leg 2'); self.assertAlmostEqual(r['pictures'][0]['largest_drift']['mm'], 1., places=2)
            with mock.patch.object(type(self), 'logged', dict(estimates=two(W))): r, C, why = self.words('part slips slowly'); self.assertIs(C[5], False)      # 2 mm after the second picture

    def test_an_error_after_the_criteria_leaves_a_result_file(self):
        """The walk of the reference run cannot be read, the lines cannot be made, or the result cannot be written as text: a result file with INVALID and the reason, what was judged stays in it, exit code 1, the last line is ALL False."""
        end = '0 the evaluation ran to its end'; good = self.with_its_registration(); self.assertIs(good['all'], True)
        def broken(res): print('half a report'); raise KeyError('planted')
        class Odd:
            def __float__(self): raise TypeError('no number either')
        for case, why in (('no bus.npz', 'the walk of the reference run could not be compared: FileNotFoundError'), ('bus.npz cut off', 'the walk of the reference run could not be compared: '), ('report', "the report could not be written: KeyError: 'planted'"), ('text', 'the report could not be written: TypeError: no number either')):
            with self.subTest(case), tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()) as text, contextlib.ExitStack() as st:
                res = copy.deepcopy(good); self.assertIsNotNone(res['first_calculation_s'])
                if case == 'bus.npz cut off':
                    with open(os.path.join(folder, 'bus.npz'), 'wb') as f: f.write(b'PK' + 40 * b'x')
                if case == 'report': st.enter_context(mock.patch.object(J, 'report', broken))
                if case == 'text': res['slip'] = dict(res['slip'], more=Odd())
                st.enter_context(mock.patch.object(J, 'judge', return_value=res)); code = J.main(['x', folder, os.path.join(folder, 'out.json')] + ([folder] if 'bus' in case else []))
                with open(os.path.join(folder, 'out.json')) as f: x = json.load(f)
                self.assertEqual((code, x['all'], x['criteria'][end]), (1, False, None)); self.assertEqual({k: v for k, v in x['criteria'].items() if k != end}, good['criteria']); self.assertIn('error of the evaluation: ' + why, x['invalid']); self.assertIn(why, x['no_word'][end]); self.assertIn(why, x['first_missing'])
                y = text.getvalue().splitlines(); self.assertTrue(y[0].startswith('INVALID RUN: error of the evaluation: ' + why), y[0]); self.assertEqual(y[-1].strip(), 'ALL False'); self.assertNotIn('half a report', y); self.assertEqual(sum(z.startswith(end) and 'NO WORD (so the run has not passed): ' + why in z for z in y), 1); self.assertEqual(sum(z.endswith(' PASS') for z in y), 11)
                with self.assertRaises(FileExistsError): J.main(['x', folder, os.path.join(folder, 'out.json')])      # a result is never written over

    def test_a_record_that_cannot_be_judged_has_a_result_file(self):
        """An exception of the evaluation: a result file with no criterion, `all` False and the reason, one line NO WORD, exit code 1."""
        for fault, why in (('other run', 'ValueError: no run B record'), ('no record', 'record not written'), ('place of the turn is empty', 'names no turn'), ('row check: part_wall None', 'TypeError'), ('a row without its time', 'not finite'), *((n, 'run B ended before its driver made a step: its log has no event. End of the run: run B: end of leg 2') for n in ('no event of the driver', 'events not recorded')), *((n, 'run B ended before its driver made a step: its log has no event. End of the run: ' + (stop or why)) for n, (_, why, stop) in EARLY.items())):
            with self.subTest(fault), tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()) as text:
                self.record(folder, fault); code = J.main(['x', folder, os.path.join(folder, 'out.json')])
                with open(os.path.join(folder, 'out.json')) as f: x = json.load(f)
                self.assertEqual((code, x['criteria'], x['all'], all(x['criteria'].values())), (1, {'0 the record can be judged': None}, False, False)); self.assertIn(why, x['not_judged']); self.assertEqual(x['first_missing'], x['not_judged']); self.assertTrue(text.getvalue().startswith('NO WORD on any criterion')); self.assertTrue(text.getvalue().endswith('ALL False\n')); self.assertNotIn('PASS', text.getvalue())

    def test_3_distance(self):
        self.breaks(3, 'part at the rack', 'another part in the hand', 'finger at another part')
        r = self.at_the_end('finger at another part'); self.assertGreater(r['part_rack']['least_mm'], 79.); self.assertLess(r['hand_rack']['least_mm'], 5.); self.assertEqual(r['hand_rack']['pair'][1], 'part_S16')
    def test_4_following(self):
        self.breaks(4, 'arm lags', 'target is no number'); self.assertTrue(np.isnan(self.at_the_end('target is no number')['follow_mm']))      # the value in the middle of the record, all others far below the limit: max of Python would skip it
    def test_4_rows_as_planned(self):
        """The rows that were played are read at the film times only. A row in between that is broken, or a missing one, gives NO WORD on criterion 4 and leaves every other word."""
        four = [k for k in self.good['criteria'] if k.startswith('4 ')][0]; nan = float('nan'); rows = dict(stage1=101, leg1=41, leg2=51)
        def broken(change, others_stay=True):
            with tempfile.TemporaryDirectory() as folder:
                self.record(folder); p = os.path.join(folder, 'insert_log.json')
                with open(p) as f: log = json.load(f)
                change(log['run_b'])
                with open(p, 'w') as f: json.dump(log, f)
                with mock.patch.object(J, 'FULL', self.full), mock.patch.object(J, 'slot_walls', return_value=dict(open=None)), mock.patch.object(J, 'place', return_value=dict(open=9.)): r = J.judge(folder)
            self.last = r
            if not others_stay: return r['criteria'][four], r['no_word'].get(four, '')
            others = lambda x: {k: v for k, v in x['criteria'].items() if k not in (four, self.ZERO)}; self.assertEqual(others(r), others(self.good)); return r['criteria'][four], r['no_word'].get(four, '')
        self.assertEqual(broken(lambda L: None), (True, ''))      # 0 is left out: without a registration it has NO WORD only as long as everything else passes
        def value(n, i, v): return lambda L: self.leg(L, n)['q'][i].__setitem__(4, v)
        def without(n, i, *keys): return lambda L: [self.leg(L, n)[k].pop(i) for k in keys]
        for n, m in rows.items():
            film = lambda i: (n, i) != ('stage1', 100) and abs(round((dict(stage1=1., leg1=2., leg2=2.5)[n] + .01 * i) * 10) - (dict(stage1=1., leg1=2., leg2=2.5)[n] + .01 * i) * 10) < 1e-6      # the film of this record has a row every 0.1 s; at the last row of stage 1 leg 1 starts, so nobody reads it
            for i, v in ((0, nan), (m // 2 + 3, nan), (m - 1, nan), (m // 2 + 3, None), (m // 2 + 3, float('inf'))):
                with self.subTest(part=n, row=i, value=v):
                    word, why = broken(value(n, i, v))
                    if film(i): self.assertIs(word, False); self.assertIn('1 of %d rows without 8 finite' % m, self.last['rows_not_as_planned'][0]); continue      # the wrist is compared with this row: NOT PASSED, as before
                    self.assertIsNone(word); self.assertIn('%s: 1 of %d rows without 8 finite joint values, first at %.2f s' % (n, m, .01 * i), why)
            i = next(k for k in range(m // 3, m) if film(k))
            for j, v in ((6, nan), (6, None), (7, nan)):      # also the last wrist joint, which does not move the measured point
                with self.subTest(part=n, film_row=i, joint=j, value=v): word, why = broken(lambda L: self.leg(L, n)['q'][i].__setitem__(j, v)); self.assertIs(word, False); self.assertIn('1 of %d rows without 8 finite' % m, self.last['rows_not_as_planned'][0])
            with self.subTest(part=n, missing='last row'): word, why = broken(without(n, -1, 'q', 't')); self.assertIsNone(word); self.assertIn('%s: %d rows, the last at %.3f s, planned end' % (n, m - 1, .01 * (m - 2)), why)
            with self.subTest(part=n, missing='row in between'): word, why = broken(without(n, 7, 'q', 't')); self.assertIsNone(word); self.assertIn('%s: rows not every 10 ms from 0 on' % n, why)
            with self.subTest(part=n, missing='first row'): word, why = broken(without(n, 0, 'q', 't')); self.assertIsNone(word); self.assertIn('%s: rows not every 10 ms from 0 on' % n, why)
            with self.subTest(part=n, twice='row in between'): word, why = broken(lambda L: [self.leg(L, n)[k].insert(7, self.leg(L, n)[k][7]) for k in ('q', 't')]); self.assertIsNone(word); self.assertIn('%s: rows not every 10 ms from 0 on' % n, why)
            i = m // 2 + 3
            def off(by): return lambda L: self.leg(L, n)['q'][i].__setitem__(4, self.leg(L, n)['q'][i][4] + by)
            with self.subTest(part=n, jump='.5 rad between two film rows'): self.assertEqual(broken(off(.5)), (False, ''))
            v = lambda k: self.HOLD[4] + (.05 if n != 'stage1' else .05 * (3 * (.01 * k) ** 2 - 2 * (.01 * k) ** 3)); room = SP.V_LIM * .01 - (v(i) - v(i - 1))      # so far this row may go up before the step to it is above the limit of the planner
            with self.subTest(part=n, jump='just below and just above the limit'): self.assertEqual((broken(off(room - 1e-5)), broken(off(room + 1e-5))), ((True, ''), (False, '')))
            def renumbered(L): x = self.leg(L, n); del x['q'][10:30]; del x['t'][-20:]
            with self.subTest(part=n, missing='20 rows, times without a gap'): word, why = broken(renumbered); self.assertIs(word, False if n == 'stage1' else None)      # stage 1 moves there: the step over the lost rows is 0.0094 rad. The legs of this record stand still: the number of rows tells
        for n in ('leg1', 'leg2'):
            with self.subTest(part=n, missing='planned time'): word, why = broken(lambda L: self.leg(L, n).update(t_to_stop_s=None)); self.assertIsNone(word); self.assertEqual(why, 'the played rows are not the whole plan: %s: planned end NOT RECORDED' % n)
            with self.subTest(part=n, planned_time='a list'): self.assertEqual(broken(lambda L: self.leg(L, n).update(t_to_stop_s=[self.leg(L, n)['t_to_stop_s']])), (None, 'the played rows are not the whole plan: %s: planned end NOT RECORDED' % n))
        for n, m in rows.items():
            i, short = m // 2 + 3, 'the played rows are not the whole plan: %s: 1 of %d rows without 8 finite joint values, first at %.2f s' % (n, m, .01 * (m // 2 + 3))
            for what, form in (('7 values', lambda q: q[:7]), ('9 values', lambda q: q + [0.]), ('no value', lambda q: []), ('null', lambda q: None), ('a number', lambda q: 1.), ('a text in it', lambda q: q[:4] + [str(q[4])] + q[5:]), ('a yes in it', lambda q: q[:4] + [True] + q[5:]), ('a list in it', lambda q: q[:4] + [[q[4]]] + q[5:])):
                with self.subTest(part=n, row=what): self.assertEqual(broken(lambda L: self.leg(L, n)['q'].__setitem__(i, form(self.leg(L, n)['q'][i]))), (None, short))      # one bad row, not the whole evaluation
            for what, change in (('one row of joints less', lambda L: self.leg(L, n)['q'].pop()), ('one time less', lambda L: self.leg(L, n)['t'].pop()), ('null', lambda L: self.leg(L, n).update(q=None))):
                with self.subTest(part=n, joints=what): self.assertEqual(broken(change, False), (None, 'judged without a part of the record that has no usable time or pose, or no rows: ' + n))
        def again(L, noted=True):
            L['wrist_pictures'][0]['t_picture'] = 3.104
            if noted: L['events'].append([3.103, 'no wrist picture within 0.1 s'])
        with self.subTest('the first picture did not come, the driver asked again'): self.assertEqual(broken(again), (True, ''))
        with self.subTest('later picture, nothing noted'): self.assertEqual(broken(lambda L: again(L, False)), (None, 'the played rows are not the whole plan: stage1: 101 rows, the last at 1.000 s, planned end 1.104 s'))
        with self.subTest('jump and a missing row'):
            def both(L): self.leg(L, 'leg1')['q'][30][4] += .5; [self.leg(L, 'leg1')[k].pop(7) for k in ('q', 't')]
            self.assertEqual(broken(both), (False, '')); said = self.printed(self.last); self.assertEqual(len(self.last['target_jumps']), 1); self.assertEqual(self.last['rows_not_as_planned'], ['leg1: rows not every 10 ms from 0 on'])
            self.assertIn('PLAYED ROWS AGAINST THE PLAN (criterion 4): leg1: rows not every 10 ms from 0 on', said); self.assertTrue([x for x in said if x.startswith('ARM TARGET JUMPS (criterion 4 is not passed): leg1: ')])
        self.assertEqual((self.good['rows_not_as_planned'], self.good['target_jumps']), ([], [])); self.assertFalse([x for x in self.printed(self.good) if 'PLAYED ROWS' in x or 'JUMPS' in x])
        with self.subTest('refused before the first picture'), tempfile.TemporaryDirectory() as folder:
            self.record(folder)
            with open(os.path.join(folder, 'insert_log.json')) as f: L = json.load(f)['run_b']
            self.assertEqual(J.rows_not_as_planned(J.usable(dict(L, state='refused', wrist_pictures=[]))[0]), (['stage1: planned end NOT RECORDED'], []))      # a leg was played: there was a picture
            L['played'] = L['played'][:1]; self.assertEqual(J.rows_not_as_planned(J.usable(dict(L, state='refused', wrist_pictures=[]))[0]), ([], ['stage1: 101 rows, number NOT COMPARED, the run ended before its first hand picture']))
        for what, change in (('wait', lambda L: L['waits'].update(picture_after_s=[1.])), ('time of the picture', lambda L: L['wrist_pictures'][0].update(t_picture=[3.002]))):
            with self.subTest('a list instead of a number', value=what): self.assertEqual(broken(change), (None, 'the played rows are not the whole plan: stage1: planned end NOT RECORDED'))
        with self.subTest('no picture after stage 1'): word, why = broken(lambda L: L.update(wrist_pictures=[])); self.assertIsNone(word); self.assertEqual(why, 'the played rows are not the whole plan: stage1: planned end NOT RECORDED')
    def test_5_drift(self): self.breaks(5, 'part slips', 'part leaves the hand', 'part sideways', 'part sinks', 'part turns about a corner', 'refused at once')
    ZERO = '0 valid: settings of the run as registered'

    def fine(self, r):
        """Every other criterion passes; the made-up record has the form of a log as up to r2 and no registration, and without one no run is PASSED."""
        self.assertEqual([k for k, v in r['criteria'].items() if v is not True], [self.ZERO], r['no_word']); self.assertEqual([int(k.split()[0]) for k in r['criteria']], [*range(1, 11), 0]); self.assertIs(r['criteria'][self.ZERO], None); self.assertIs(r['all'], False)
        self.assertEqual(r['no_word'], {self.ZERO: 'no registration given to the evaluation: the settings of this run were compared with nothing'})

    def with_its_registration(self, fault=''):
        """The same made-up run with its registration and with these settings in its log."""
        from .run_b_live import SETTINGS_BLOCK
        with mock.patch.object(type(self), 'drift', self.DRIFT), mock.patch.object(type(self), 'registration', '\n'.join((SETTINGS_BLOCK[0], *self.LINES, SETTINGS_BLOCK[1])) + '\n'): return self.at_the_end(fault)

    def passes(self, fault=''):
        """Asked twice: without a registration ten criteria that pass and no word on 0, with it PASSED. Returns the first result."""
        r = self.at_the_end(fault); self.fine(r); x = self.with_its_registration(fault); self.assertEqual([k for k, v in x['criteria'].items() if v is not True], [], x['no_word']); self.assertEqual((x['all'], len(x['criteria']), x['no_word']), (True, 11, {})); return r

    def test_no_run_is_passed_without_its_registration(self):
        """The log of the good run has no place that r2 did not have, and every criterion from 1 to 10 passes: with nothing to compare its settings with, the run is not PASSED. A run that has not passed keeps its words, nothing is added. With the registration and its settings in the log: PASSED."""
        self.fine(self.good); y = self.printed(self.good); self.assertEqual(self.code, 1); self.assertEqual(y[-1].strip(), 'ALL False'); self.assertTrue([x for x in y if x.startswith(self.ZERO) and 'NO WORD (so the run has not passed): no registration given' in x]); self.assertIn('FIRST MISSING ENTRY: 0: no registration given to the evaluation: the settings of this run were compared with nothing', y)
        self.assertTrue([x for x in y if x.startswith('record of this run') and x.endswith('registration: NONE, so this run cannot be PASSED')])
        for fault in ('touch', 'slot 1000 s', 'body moves'): r = self.at_the_end(fault); self.assertNotIn(self.ZERO, r['criteria']); self.assertIs(r['all'], False)
        r = self.with_its_registration(); self.assertIs(r['all'], True); y = self.printed(r); self.assertEqual((self.code, y[-1].strip()), (0, 'ALL True')); self.assertTrue([x for x in y if x.startswith('record of this run') and x.endswith('registration: sha256 ' + r['registration_sha256'][:16])])

    def test_2_the_carry_starts_before_the_take_over(self):
        """A start of the carry after the take-over with a count that fits: contacts of run B were not counted, NO WORD. At the take-over itself it is good."""
        two = next(k for k in self.good['criteria'] if k.startswith('2 ')); self.passes('the carry starts at 0. s')
        for at in ('.001', '1.5'):
            with self.subTest(at): r = self.at_the_end('the carry starts at %s s' % at); self.assertEqual({k: v for k, v in r['criteria'].items() if v is not True}, {two: None}); self.assertEqual(r['no_word'], {two: 'the carry starts at %.3f s, later than the take-over at 0.000 s: the contacts in between were not counted' % float(at)})

    def test_6_the_end_of_the_run_is_not_too_early(self):
        """The last state lies 3.0 ms before the end of the run, 2.0 ms at the general exit of the carry. 1 ms or none: end of the run and count are both too small, NO WORD on 6."""
        six = '6 body turn < 0.5 deg, shift < 3 mm'
        with mock.patch.object(type(self), 'state_end', 4014):
            for n in (0, 1): self.passes('the run ends earlier by %d ms' % n)
            for n in (2, 3): r = self.at_the_end('the run ends earlier by %d ms' % n); self.assertEqual({k: v for k, v in r['criteria'].items() if v is not True}, {six: None}); self.assertEqual(r['no_word'][six], '1 kHz record of the attitude ends %.1f ms before the end of the run at %.3f s, 3.0 ms are expected' % (3. - n, 4.017 - n / 1e3))

    def test_8_slots_in_the_times_with_the_late_picture(self):
        """The driver writes the calculations before stage 1 a second time, with their slots: these are compared, too."""
        said = lambda n: self.at_the_end('late picture, its times: ' + n)['other_slots']; say = 'slot of %s (times with the late picture): %s in the log, %s by setting or program'; self.assertEqual(said('good'), [])
        self.assertEqual([said(n) for n in ('slot 9 s', 'no slot', 'unknown name')], [[say % ('dock wrist estimate', '9 s', '3.5 s')], [say % ('dock wrist estimate', 'NOT RECORDED', '3.5 s')], [say % ('something new', '1 s', 'NOT KNOWN')]])
        one, eight = (next(k for k in self.good['criteria'] if k.startswith(n)) for n in ('1 ', '8 '))
        r = self.at_the_end('late picture, its times: as the driver writes them'); self.assertEqual((r['other_slots'], r['missing_in_the_record']), ([], [])); self.assertEqual((r['criteria'][one], r['criteria'][eight]), (True, True))      # the four calculations before stage 1 with the setting on, as in f2
        r = self.at_the_end('late picture, its times: row check 6 s'); self.assertEqual(r['other_slots'], [say % ('stage 1 row check', '6 s', '2.5 s')]); self.assertEqual((r['criteria'][one], r['criteria'][eight]), (True, None))

    def test_missing_film_rows_and_head_pictures_are_printed(self):
        line = lambda r: next(y for y in self.printed(r) if y.startswith('record of this run (reported): ')); say = 'film rows missing %s before the take-over (from the first picture on) and %d after it (0 and 0 expected); fits of head pictures in the log: %s;'
        self.assertIn(say % (0, 0, 1), line(self.good)); self.assertIn(say % (4, 0, 1), line(self.at_the_end('film rows missing before the take-over'))); self.assertIn(say % (0, 1, 1), line(self.at_the_end('a row is missing'))); self.assertIn(say % (0, 0, 2), line(self.at_the_end('computing time of a head picture 0'))); self.assertIn(say % (0, 0, 'NOT RECORDED'), line(self.at_the_end('head pictures: None')))

    def test_slots_against_the_registration(self):
        """Source and target slot of config.json are those of the registration, or there is NO WORD on criterion 0. Up to f2 no registration has the two lines: said, and no word changes."""
        from .run_b_live import SETTINGS_BLOCK
        text = '\n'.join((SETTINGS_BLOCK[0], *self.LINES, SETTINGS_BLOCK[1])) + '\n'; new = dict(held_part='part_S15', leg_forces='off', leg_law=dict(forces='off'))
        def run(lines, logged): 
            with mock.patch.object(type(self), 'drift', self.DRIFT), mock.patch.object(type(self), 'registration', text + lines), mock.patch.object(type(self), 'logged', logged): return self.at_the_end()
        S, T = self.SLOTS.splitlines(True); self.assertEqual((S, T), ('SOURCE_SLOT = S15\n', 'TARGET_SLOT = D01\n')); nothing = dict()
        for lines, logged, why in ((S + T, new, ''), (S + T, nothing, ''), ('', nothing, None),
                                   (S + 'TARGET_SLOT = D02\n', new, 'TARGET_SLOT: config.json D01, registration D02'), (S + 'TARGET_SLOT = D02\n', nothing, 'TARGET_SLOT: config.json D01, registration D02'), ('SOURCE_SLOT = S13\n' + T, new, 'SOURCE_SLOT: config.json S15, registration S13'),
                                   ('', new, 'SOURCE_SLOT: NOT NAMED in the registration; TARGET_SLOT: NOT NAMED in the registration'), (S, new, 'TARGET_SLOT: NOT NAMED in the registration'), (T, new, 'SOURCE_SLOT: NOT NAMED in the registration'), (S, nothing, 'TARGET_SLOT: NOT NAMED in the registration'),
                                   (S + T + T, new, 'TARGET_SLOT: no single line TARGET_SLOT = SLOT in the registration'), (S + 'TARGET_SLOT = D1\n', new, 'TARGET_SLOT: no single line TARGET_SLOT = SLOT in the registration'), (S + 'TARGET_SLOT=D01\n', new, 'TARGET_SLOT: no single line TARGET_SLOT = SLOT in the registration'), (S + '  ' + T, new, 'TARGET_SLOT: NOT NAMED in the registration')):
            with self.subTest(lines=lines, new=bool(logged)):
                r = run(lines, logged); self.assertEqual(r['invalid'], ''); self.assertEqual({k for k, v in r['criteria'].items() if v is not True}, {self.ZERO} if why else set()); self.assertEqual(r['all'], not why); said = 'NOT COMPARED' if why is None else why or 'as registered'
                self.assertEqual(r['slots_against_the_registration'], said); self.assertIn('source and target slot against the registration: ' + said, self.printed(r))
                if why: self.assertIsNone(r['criteria'][self.ZERO]); self.assertEqual(r['no_word'], {self.ZERO: 'slots of the run: ' + why})
        with self.subTest('another setting is wrong, too'): r = run('', dict(new, leg_forces='all', leg_law=dict(forces='all'))); self.assertIs(r['criteria'][self.ZERO], False)      # INVALID stays INVALID
        self.assertNotIn('slots_against_the_registration', self.good); self.assertFalse([x for x in self.printed(self.good) if 'against the registration' in x])      # a log as up to r2, no registration
        with tempfile.TemporaryDirectory() as folder:                                                          # a target slot that is missing is named
            self.record(folder); p = os.path.join(folder, 'config.json')
            with open(p) as f: config = json.load(f)
            for x in (None, '', 'S15', 'left out'):
                with open(p, 'w') as f: json.dump({k: v for k, v in dict(config, transfer=x).items() if x != 'left out' or k != 'transfer'}, f)
                with self.subTest(transfer=x), self.assertRaisesRegex(ValueError, 'target slot missing: .* in config.json is no slot of the destination rack'): J.judge(folder)

    # a good registration of the made-up record, and its numbers of the drift rule
    SLOTS = 'SOURCE_SLOT = S15\nTARGET_SLOT = D01\n'
    LINES = 'TRIM_RUN_B_DRIFT_A_MM=2.0', 'TRIM_RUN_B_DRIFT_B_MM_S=2.0', 'TRIM_RUN_B_BODY_MOTION_MM=5.2,0.1,1.9;0.7,0.1,0.9', 'TRIM_RUN_B_ARM_LAG_MM=0.5,0.1,0.8', 'TRIM_RUN_B_MOVED_PART_MM=1.0', 'TRIM_RUN_B_RACK_CHECK=log', 'TRIM_RUN_B_GOAL_BODY=1', 'TRIM_RUN_B_STOP_LIFT_MM=6', 'TRIM_WAIST_LAW=diff', 'TRIM_RUN_B_REST_HEIGHT=legs', 'TRIM_RUN_B_REST_STILL=1', 'TRIM_RUN_B_PICTURE_AFTER_S=1.0', 'TRIM_RUN_B_STOP_PICTURE_AFTER_S=0.5', 'TRIM_RUN_B_CPUS=0-1', 'TRIM_RUN_B_CAP_S=90', 'TRIM_RUN_B_LATE=refuse'
    DRIFT = dict(a_mm=2., b_mm_s=2., body_mm=[[5.2, .1, 1.9], [.7, .1, .9]], lag_mm=[.5, .1, .8])

    def test_settings_against_the_registration(self):
        """Log and registration name the same settings, or the run is INVALID: also when the log names none. Criterion 5 takes the numbers of the log. The sha256 of the text that was compared is in the result."""
        import hashlib
        from .run_b_live import SETTINGS_BLOCK
        lines = self.LINES
        text = 'Up to r2: TRIM_RUN_B_DRIFT_A_MM=3.0\n' + '\n'.join((SETTINGS_BLOCK[0], *lines, SETTINGS_BLOCK[1])) + '\n'; good = self.DRIFT; name = '0 valid: settings of the run as registered'
        def run(drift, registration, fault='', **logged):
            if set(logged) & set(J.SINCE_F2): logged = dict(dict(held_part='part_S15'), **logged)      # a log with one of the younger places names the held part, too
            if 'leg_forces' in logged: registration += self.SLOTS                                        # and one of the present program needs both slots in the registration
            with mock.patch.object(type(self), 'drift', drift), mock.patch.object(type(self), 'registration', registration), mock.patch.object(type(self), 'logged', logged): return self.at_the_end(fault)
        r = run(good, text); self.assertTrue(r['all'], r['criteria']); self.assertEqual((r['invalid'], r['criteria'][name], r['registration_sha256']), ('', True, hashlib.sha256(text.encode()).hexdigest())); self.assertIsNone(self.good['criteria'][name])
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
                r = run(drift, reg, **logged); self.assertFalse(r['all']); self.assertFalse(r['criteria'][name]); self.assertIn(why, r['invalid']); marked, late_on = logged.get('late') == 'mark', isinstance((logged.get('late_picture') or {}).get('setting'), dict); self.assertEqual([k[:2] for k, v in r['criteria'].items() if k != name and not v], ['8 '] if marked else ['4 ', '8 '] if logged.get('slots', '') is None else ['1 '] if late_on else [], r['criteria'])      # late results only marked: not the exact mode either; a log that does not name the slots: NO WORD on 8, too, and on 4: the planned end of a leg is not known then
                if logged.get('slots', '') is None: k = next(k for k in r['criteria'] if k.startswith('8 ')); self.assertIs(r['criteria'][k], None); self.assertIn('NOT RECORDED by setting or program', r['no_word'][k])      # no word, not "late"
        arm = text.replace(lines[0], 'TRIM_LEFT_ARM_TERM=1\n' + lines[0]); on, off = (dict(left_arm_term=x, leg_law=dict(left_arm_term=x)) for x in (True, False))      # the term for the left arm: not named in the registration means off
        says_nothing = 'left_arm_term: a part of the path was played, but the law that ran does not say whether it had the term'
        for reg, fault, logged, why in ((arm, '', on, ''), (text, '', off, ''), (text, '', {}, ''), (text, '', on, 'left_arm_term: log True, registration False'), (arm, '', off, 'left_arm_term: log False, registration True'), (arm, '', {}, 'left_arm_term: log False, registration True'), (arm, '', dict(on, leg_law=dict(left_arm_term=False)), 'left_arm_term: log setting True, law False, registration True'),
                                        (text, 'left arm term: null', {}, 'left_arm_term: log setting None, law None, registration False; ' + says_nothing), (arm, 'left arm term, law says nothing', {}, says_nothing)):
            with self.subTest(left_arm=(reg == arm, fault, logged)): r = run(good, reg, fault, **logged); self.assertEqual((r['invalid'], r['criteria'][name], r['all']), (why, not why, not why))
        leg = text.replace(lines[0], 'TRIM_LEG_FORCES=stage1\n' + lines[0]); one, nothing = dict(leg_forces='stage1', leg_law=dict(forces='stage1')), 'leg_forces: a part of the path was played, but the law that ran does not say which forces it had'      # the forces of the planned movement: the registration has to name a value that is not off
        for reg, logged, why in ((leg, one, ''), (text, one, 'leg_forces: log stage1, registration off'), (leg, {}, 'leg_forces: log off, registration stage1'), (leg, dict(one, leg_law=dict(forces='all')), 'leg_forces: log setting stage1, law all, registration stage1'), (text, dict(leg_forces='off', leg_law=dict(forces='off')), ''),
                                 (leg.replace('=stage1', '=all'), one, 'leg_forces: log stage1, registration all'), (leg, dict(leg_forces='stage1'), nothing), (text, dict(leg_forces='off'), nothing), (text, dict(leg_law=dict(forces=False)), '')):      # the last one: a log before this setting
            with self.subTest(leg_forces=logged, reg=reg == text): r = run(good, reg, '', **logged); self.assertEqual((r['invalid'], r['criteria'][name], r['all']), (why, not why, not why))
        edge = text.replace(lines[0], 'TRIM_REST_EDGE_WINDOW=pelvis\n' + lines[0]); both = lambda a, b: dict(edge_window=dict(setting=a, used=b))      # the window of the rest fit: pelvis has to be registered, not named means floor
        for reg, logged, why in ((edge, both('pelvis', 'pelvis'), ''), (text, both('floor', 'floor'), ''), (edge.replace('=pelvis', '=floor'), {}, ''), (text, both('pelvis', 'pelvis'), 'edge_window: log pelvis, registration floor'), (edge, {}, 'edge_window: log floor, registration pelvis'), (edge, both('pelvis', 'floor'), 'edge_window: log setting pelvis, window of the program floor, registration pelvis')):
            with self.subTest(edge_window=logged, reg=reg == text): r = run(good, reg, '', **logged); self.assertEqual((r['invalid'], r['criteria'][name], r['all']), (why, not why, not why))
        for own, why in ((True, ''), (False, 'left_arm_term: log setting True, law True, laws of the take-over [False], registration True')):      # the law of the take-over, asked in the record of the balance
            with self.subTest(take_over=own), mock.patch.object(type(self), 'balance', dict(balance=dict(h_law=True, left_arm_term=own))): r = run(good, arm, '', **on); self.assertEqual((r['invalid'], r['criteria'][name]), (why, not why))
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
        self.assertEqual([y.split()[4] for y in have if y.endswith('MET: a_mm 1.5, lowest_mm 1.5' + J.A_SAYS)], ['a_for_this_height']); self.assertEqual(sum('SETTING a' in y for y in have), 1)
        res['start_conditions'] = None; self.assertIn('conditions of the registration: NO RECORD', printed(res))

    def printed(self, res):
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=dict(res)), contextlib.redirect_stdout(io.StringIO()) as text: self.code = J.main(['x', folder, os.path.join(folder, 'out.json')])
        return text.getvalue().splitlines()

    def test_movement_in_the_hand_is_printed(self):
        """Three numbers, each with its start and its point; and beside the row with the least room the largest true drift since the picture. 1 mm/s from 1 s to 4 s, the picture at the feet gate at 0 s, those of the legs at 1 s and 4 s."""
        start = 'movement of the part in the hand up to the end of the record at 4.00 s (from the true record, reported, no limit): since the first step of the carry '
        r = self.passes('part slips slowly'); self.assertEqual(r['slip'], dict(end_s=4., first_carry_step=None, picture=dict(picture_s=0., row_s=0., farthest_mm=3., turn_deg=0.), last_second=dict(seconds=1., farthest_mm_per_s=1., turn_deg_per_s=0.)))
        self.assertIn(start + 'NO RECORD; since the picture at the feet gate (0.000 s, row 0.00 s) 3.00 mm at the outer point that moved most, 0.00 deg; in the last second 1.00 mm/s at the outer point that moved most, 0.000 deg/s', self.printed(r))
        x = r['pictures'][0]; self.assertEqual((x['worst_point_then']['after_s'], x['worst_point_then']['total_mm']), (0., 0.)); b, a = J.CREEP_R2; self.assertEqual(x['largest_drift'], dict(mm=3., after_s=3., allowed_then_mm=round(3 * b + a, 2)))
        self.assertTrue([y for y in self.printed(r) if '(the row with the LEAST ROOM to the allowance, not the largest drift); largest true drift of its outer points, the largest value over all film rows since the picture (up to the next picture or the end of the record), 3.00 mm, 3.00 s after the picture (allowed then %.2f mm)' % (3 * b + a) in y])
        x = self.at_the_end('part turns about a corner')['slip']; self.assertAlmostEqual(x['picture']['turn_deg'], 3., 3); self.assertAlmostEqual(x['last_second']['turn_deg_per_s'], 1., 3)      # the farthest point, not the origin of the part
        P = part_points(); P = P[ConvexHull(P).vertices]; Y = Rot.from_euler('y', 3., degrees=True).as_matrix(); self.assertAlmostEqual(x['picture']['farthest_mm'], 1e3 * np.linalg.norm((P - P[0]) @ (Y - np.eye(3)).T, axis=1).max(), delta=.02)
        T, W = np.arange(0., 3.001, .04), np.eye(4); held = lambda i: W; carry = dict(drift_end_mm=29.489, drift_end_deg=8.929); x = J.slip_in_the_hand(T, held, P, 1.23, carry); self.assertEqual((x['first_carry_step'], x['picture']['row_s']), (dict(origin_mm=29.489, turn_deg=8.929), 1.24))
        self.assertIn('since the first step of the carry 29.5 mm and 8.9 deg (origin of the part, audit.json); since', ' '.join(self.printed(dict(r, slip=x))))
        for at in (None, float('nan'), 3.2, -1.): self.assertIsNone(J.slip_in_the_hand(T, held, P, at, {})['picture'], at)      # no picture, or none inside the record
        self.assertIsNone(J.slip_in_the_hand(T[:20], held, P, 0., {})['last_second']); self.assertEqual([y.count('NO RECORD') for y in self.printed(dict(r, slip=J.slip_in_the_hand(T[:20], held, P, None, {}))) if y.startswith('movement of the part in the hand')], [3])

    def test_reserve_of_the_hand_is_printed(self):
        """Distance less all allowances of the drift rule, with the numbers of run f2; the sign is that of the rule itself."""
        from . import run_b_flow as RBF
        rule = dict(a_mm=1.5, b_mm_s=2., body_mm=[[1.6, .5, 1.3], [2.3, 1.5, 1.7]], lag_mm=[.7, .3, 1.]); played = self.first_log()['played']
        def run(one, two, drift=rule):
            for x, hand in zip(played[1:], (one, two)): x['margins_mm'] = None if hand is None else {'part_z-': 33., 'part_y-': 26., 'part_y+': 26., 'hand': hand}
            with mock.patch.object(type(self), 'drift', drift), mock.patch.object(type(self), 'logged', dict(self.logged, played=played)): return self.at_the_end()
        r = run(151.18406597490895, 11.153646110603766); x = r['hand_reserve_mm']; self.assertEqual(x, dict(leg1=dict(distance_mm=151.184, fixed_mm=5., measurement_mm=2., body_mm=1.6, lag_mm=1., left_mm=141.584), leg2=dict(distance_mm=11.154, fixed_mm=5., measurement_mm=2., body_mm=2.3, lag_mm=1., left_mm=.854)))
        line = 'reserve of the planner for the hand in %s (reported): '; self.assertIn(line % 'leg2' + 'smallest distance 11.154 mm - 5.0 fixed - 2.0 error of the measurement - 2.3 largest body motion - 1.0 largest lag of the arm = 0.854 mm left', self.printed(r)); self.assertIn('11.154 mm (the smaller one of planner and picture) - 5.0', ' '.join(self.printed(dict(r, rack_refuses=True))))
        for hand in (10.299, 10.301): self.assertEqual(run(50., hand)['hand_reserve_mm']['leg2']['left_mm'] >= 0, RBF.drift_ok(1., hand, 'hand', 1.5, 2., RBF.body_of(rule, 2, 'hand'), RBF.lag_of(rule, 'hand'))[0], hand)
        for r in (run(50., None), self.good): self.assertIsNone(r['hand_reserve_mm']['leg2']); self.assertIn(line % 'leg2' + 'NOT RECORDED (leg not played, or no distance or no drift rule in the log)', self.printed(r))

    def test_end_texts_old_and_new_and_where_held_comes_from(self):
        """The end texts up to f2 and the new ones fit the same state of the program. "Held" is a word of the evaluation, from the true record only: a lost part is named whatever the end text says."""
        new = J.OWN_ERROR.search(HOLD_SAID); self.assertIsNone(new)
        for state, stops in (('', ('run B: end of leg 2 reached, 1.0 s standstill complete; part held, NOT released, NOT placed', 'run B: end of leg 2 reached, 1.0 s standstill complete; ' + HOLD_SAID)), ('refused', ('run B stopped by name in the slot, part held, NOT placed (at the 0.20 m stop): x', 'run B stopped by name in the slot; %s (at the 0.20 m stop): x' % HOLD_SAID))):
            for stop in stops:
                with self.subTest(stop): self.assertEqual([v for k, v in self.at_the_end(state, stop=stop)['criteria'].items() if k.startswith('1 ')], [True])
        yes, no = self.good, self.at_the_end('lost', stop='run B: end of leg 2 reached, 1.0 s standstill complete; part held, NOT released, NOT placed'); self.assertEqual((yes['part_held']['held'], no['part_held']['held']), (True, False))
        for r, word in ((yes, 'yes'), (no, 'NO, PART LOST')): self.assertEqual(sum(y.startswith('part held to the end: %s. This is from the TRUE RECORD of the simulation, the program itself does not measure it.' % word) for y in self.printed(r)), 1)

    BENDS = {'measured, +0.21 mm (limit 0.6)': dict(ok=True, bend=dict(measured=True, mm=.21, limit_mm=.6)), 'not measured (slope of the board not certain)': dict(ok=True, bend=dict(measured=False, why='slope of the board not certain')), 'NOT RECORDED (the log is older than this entry)': dict(ok=True), 'no rack fit in the record': None}

    def with_a_bend(self, fit, drift, registration):
        """The good run with one check of the rack in its log. The line that the judge has to print for it is this one and the word."""
        with mock.patch.object(type(self), 'drift', drift), mock.patch.object(type(self), 'registration', registration), mock.patch.object(type(self), 'logged', dict(rack_check=dict(setting='log', records=[dict(leg=1, t_picture=1., rule=0, **({} if fit is None else dict(fit=fit)))]))): return self.at_the_end(), 'rack fit of leg 1, picture at 1.0 s (reported, no rule needs a measured bend): bend of the shelf: '

    def test_bend_of_the_shelf_in_a_log_without_settings(self):
        """A log that names the check of the rack and no settings of the drift rule is younger than r2: INVALID, whatever the bend is, and nothing else fails. The bend is printed all the same."""
        for word, fit in self.BENDS.items():
            with self.subTest(word): r, line = self.with_a_bend(fit, {}, None); self.assertEqual(([k for k, v in r['criteria'].items() if not v], r['invalid'], r['all']), (['0 valid: settings of the run as registered'], 'no registration given to the evaluation', False)); self.assertIn(line + word, self.printed(r))

    def test_bend_of_the_shelf_is_printed_for_each_rack_fit(self):
        """Measured, not measured, a log up to f2, and a check without a fit, in a run whose settings are logged and registered. No criterion reads it: the run passes each time."""
        from .run_b_live import SETTINGS_BLOCK
        for word, fit in self.BENDS.items():
            with self.subTest(word): r, line = self.with_a_bend(fit, self.DRIFT, '\n'.join((SETTINGS_BLOCK[0], *self.LINES, SETTINGS_BLOCK[1])) + '\n'); self.assertTrue(r['all'], r['criteria']); self.assertEqual(r['invalid'], ''); self.assertIn(line + word, self.printed(r))
        self.assertEqual(self.good['shelf_bend'], []); self.assertFalse([y for y in self.printed(self.good) if y.startswith('rack fit of leg')])

    def test_smallest_distance_in_the_last_row_is_named(self):
        """Only when the last row is the smallest of all; a distance that stays the same is not getting smaller."""
        self.assertEqual(self.good['smallest_in_the_last_row'], {}); self.assertFalse([y for y in self.printed(self.good) if 'LAST ROW' in y])
        r = self.at_the_end('part comes closer to the wrist'); x = r['smallest_in_the_last_row']; self.assertIn('own', x); self.assertEqual((x['own']['now_mm'], x['own']['before_s']), (r['own']['least_mm'], 1.)); self.assertGreater(x['own']['before_mm'], x['own']['now_mm'])
        self.assertIn('own: the smallest value is the LAST ROW of the record and the gap was still getting smaller: %.2f mm, 1.00 s earlier %.2f mm. So it is the smallest value UP TO THE END OF THE RECORD, not a final one' % (x['own']['now_mm'], x['own']['before_mm']), self.printed(r))

    def test_smallest_distance_of_the_own_surfaces_in_the_last_row_is_named(self):
        """The same for the real surfaces of the own links: planted distances that fall by 0.01 mm per row, all above their limits. Reported only."""
        rows = iter(range(10 ** 6)); falls = lambda links, d: dict.fromkeys(J.OWN_SURFACE_MM, (40. - .01 * next(rows), 'a', 'b', 'surface'))
        with mock.patch.object(J, 'nearest_own', falls): r = self.passes()
        x = r['smallest_in_the_last_row']; self.assertEqual(set(x), set(J.OWN_SURFACE_MM)); y = self.printed(r)
        for rule in J.OWN_SURFACE_MM:
            self.assertEqual(x[rule]['now_mm'], min(v['least_mm'] for v in r[rule].values())); self.assertEqual(x[rule]['before_s'], 1.); self.assertAlmostEqual(x[rule]['before_mm'] - x[rule]['now_mm'], .1, places=6)      # 10 rows of 0.1 s
            self.assertTrue([z for z in y if z.startswith(rule + ': the smallest value is the LAST ROW')])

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
    def test_6_counts_from_the_tick_of_the_take_over(self):
        """The first film row is 20 or 39 ms after the tick and the body has turned by 0.3 deg in between: the film alone would show 0.3 of 0.6 deg and let the run pass. A turn inside the limit passes, with its whole size."""
        name = '6 body turn < 0.5 deg, shift < 3 mm'
        for fault, whole, film, ms in (('turn right after the take-over, film 20 ms late', .6, .3, 20.), ('turn right after the take-over, film 39 ms late', .6, None, 39.), ('smaller turn right after the take-over, film 20 ms late', .45, .25, 20.), ('smaller turn right after the take-over, film 39 ms late', .45, None, 39.)):
            with self.subTest(fault):
                tick = round(.3 - ms / 1e3, 3); r = self.at_the_end(fault); x = r['take_over']; self.assertEqual((x['turn_deg'], x['tick_s'], x['event_rest_s'], x['first_film_row_s'], x['film_later_ms'], x['no_word']), (whole, tick, tick, .3, ms, '')); self.assertEqual(x['turn_at_s'], 4.)
                if film is not None: self.assertEqual(x['turn_from_the_film_deg'], film)
                self.assertLess(x['turn_from_the_film_deg'], .5); self.assertEqual({k: v for k, v in r['criteria'].items() if v is not True}, {name: False} if whole > .5 else {self.ZERO: None}); self.assertIs(r['all'], False)
                x_ = self.with_its_registration(fault); self.assertEqual({k: v for k, v in x_['criteria'].items() if v is not True}, {name: False} if whole > .5 else {}); self.assertIs(x_['all'], whole < .5)      # the same with the registration: a small turn is PASSED
                line, = [y for y in self.printed(r) if y.startswith('take-over: ')]; self.assertEqual(self.code, 1); self.assertIn('first own leg torque at %.3f s, event "rest" at %s s, first film row 0.300 s (%s ms later). Largest turn of the body since then: %.4f deg at 4.000 s, from the attitude at 1 kHz, the last row from the film, 2 ms behind the last 1 kHz state; from the film rows alone' % (tick, tick, ms, whole), line)
        x = self.good['take_over']; self.assertEqual((x['tick_s'], x['film_later_ms'], x['turn_deg']), (0., 0., 0.)); x = self.at_the_end('body turns')['take_over']; self.assertEqual((x['turn_deg'], x['turn_from_the_film_deg'], x['no_word']), (.6, .6, ''))

    def test_6_at_every_end_of_the_record(self):
        """The run ends on a film tick (last state 2 ms before the last film row), one tick later, two later: the same words. A turn that only the last film row shows counts, although the record has no state for it; with a state at that time the two disagree."""
        name = '6 body turn < 0.5 deg, shift < 3 mm'
        for end in (3998, 3999, 4000):
            with self.subTest(end), mock.patch.object(type(self), 'state_end', end):
                r = self.passes(); self.assertEqual((r['take_over']['turn_deg'], r['take_over']['no_word'], r['take_over']['last_row_from_the_film_ms']), (0., '', {3998: 2., 3999: 1.}.get(end)))
                self.assertEqual(['the last row from the film, %d ms behind the last 1 kHz state' % (4000 - end) in y for y in self.printed(r) if y.startswith(('take-over: ', 'body turn since the take-over by axis'))], [end < 4000] * 2)
                r = self.at_the_end('body turns in the last film row only'); x = r['take_over']
                if end < 4000: self.assertEqual((r['criteria'][name], x['turn_deg'], x['turn_at_s'], x['no_word']), (False, .6, 4., ''))
                else: self.assertIsNone(r['criteria'][name]); self.assertIn('differ by 0.6000 deg at a common time', x['no_word'])

    def test_6_the_record_reaches_the_end_of_the_run(self):
        """The run ends 14 ms after the last film row, as f2 (17 ms). A turn of 1 deg in the last row of the 1 kHz record but one is seen. Without the last rows it cannot be seen, and the film does not show that time: NO WORD, already when one row is missing."""
        name = '6 body turn < 0.5 deg, shift < 3 mm'
        with mock.patch.object(type(self), 'state_end', 4014):
            self.passes(); r = self.at_the_end('body turns by 1 deg in the last row but one'); self.assertIs(r['criteria'][name], False); self.assertEqual((r['take_over']['turn_deg'], r['take_over']['turn_at_s']), (1., 4.013))
            for fault, n in (('body turns by 1 deg in the last row but one, and the last 3 rows of the 1 kHz record are missing', 3), ('the last 1 rows of the 1 kHz record are missing', 1), ('the last 14 rows of the 1 kHz record are missing', 14)):
                with self.subTest(fault): r = self.at_the_end(fault); self.assertEqual({k: v for k, v in r['criteria'].items() if v is not True}, {name: None}); self.assertEqual(r['no_word'][name], '1 kHz record of the attitude ends %.1f ms before the end of the run at 4.017 s, 3.0 ms are expected' % (3. + n)); self.assertIsNone(r['take_over']['turn_deg'])
        r = self.at_the_end('the last film row is missing'); self.assertEqual({int(k.split()[0]): v for k, v in r['criteria'].items() if v is not True}, {2: None, 3: False, 6: None}); self.assertEqual(r['largest_step_of_the_record_s'], .101)      # a film that ends early is a gap, too

    def test_film_rows_before_the_take_over_are_named(self):
        """Reported, no criterion: criterion 3 asks for every film row from the take-over on only."""
        self.assertEqual(self.good['film_before_the_take_over']['missing'], 0); self.assertFalse([y for y in self.printed(self.good) if 'rows MISSING' in y])
        r = self.passes('film rows missing before the take-over'); self.assertEqual(r['film_before_the_take_over'], dict(from_s=0., to_s=.5, rows=2, missing=4, largest_step_s=.5))
        self.assertEqual([y for y in self.printed(r) if 'rows MISSING' in y], ['film between the first picture at 0.000 s and the take-over at 0.500 s (reported, no criterion): 4 rows MISSING, 2 there, largest step 0.5000 s'])

    def test_a_log_younger_than_r2_names_its_settings(self):
        """Any place that the log of r2 does not have makes a log younger. Without the settings of the drift rule it is INVALID, also when no registration is given and when held part, leg law and every place that is younger than f1 are missing, too. `errors` and `end_kind` are in the log of r2: with nothing younger beside them the words stay as they were."""
        self.assertTrue(J.UP_TO_R2.issuperset(self.first_log())); self.assertTrue({'errors', 'end_kind'} <= J.UP_TO_R2); self.assertFalse(J.UP_TO_R2 & {*J.SINCE_F2, 'held_part', 'leg_law', 'drift_rule'})
        none = dict(part_limit_mm=None, rack_check=None, goal_choice=None, waist_law=None, rest_rules=None, cap_s=None)
        for young in ('cap_s', 'goal_choice', 'moved_before_row_0', 'part_limit_mm', 'rest_stand', 'start_conditions', 'leg_law', 'a place that comes later'):
            with self.subTest(young), mock.patch.object(type(self), 'drift', {}), mock.patch.object(type(self), 'logged', dict(none, **{young: [] if young == 'moved_before_row_0' else {}})): r = self.at_the_end(); self.assertEqual(([k for k, v in r['criteria'].items() if not v], r['invalid'], r['all']), (['0 valid: settings of the run as registered'], 'no registration given to the evaluation', False))
        with mock.patch.object(type(self), 'drift', {}), mock.patch.object(type(self), 'logged', none): r = self.at_the_end(); self.fine(r); self.assertEqual(r['criteria'], self.good['criteria'])      # with a registration this log is INVALID: it names no settings (test_settings_against_the_registration)

    def test_6_gets_no_word_without_the_record(self):
        """Record of the attitude missing, incomplete, not that of the run, or no tick in the log: no word on criterion 6, which is no pass and no refusal either. The other nine are judged as before; the exit code of the program is that of a run that has not passed."""
        name = '6 body turn < 0.5 deg, shift < 3 mm'
        for fault, why in self.BAD_RECORD.items():
            with self.subTest(fault):
                r = self.at_the_end(fault); self.assertIs(r['criteria'][name], None); self.assertIs(r['all'], False); self.assertEqual({k: v for k, v in r['criteria'].items() if k != name}, {k: v for k, v in self.good['criteria'].items() if k not in (name, self.ZERO)})
                self.assertIn(why, r['take_over']['no_word']); self.assertEqual((r['take_over']['turn_deg'], r['body_turn_deg']), (None, None)); json.dumps(r); y = self.printed(r); self.assertEqual(self.code, 1); self.assertEqual([z.endswith(' (from the film rows alone)') for z in y if z.startswith('body turn since the take-over by axis')], [True]); self.assertEqual(sum(z.startswith(name) and 'NO WORD (so the run has not passed): ' in z and why in z for z in y), 1); self.assertIn('NO WORD, ', [z for z in y if z.startswith('take-over: ')][0])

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
        for line in ('body turn since the take-over by axis (reported, no limit): at the end total 0.551 deg, roll +0.041, pitch +0.456, about the vertical +0.308; largest 0.041 / 0.456 / 0.308 (from the attitude at 1 kHz, the last row from the film, 2 ms behind the last 1 kHz state)', 'waist since the take-over (reported): at the end roll -1.61 mrad, pitch +8.50 mrad, yaw (commanded) -49.3 mrad; largest roll 5.92, pitch 8.76',
                     'distances in leg1: the program believed part to shelf / divider / opposite wall 34.28 / 26.69 / 27.39, hand 149.40 mm; true, to both racks and all other parts: part 22.10, hand 80.00 mm (80 = that or more). ' + SPAN, 'distances in leg2: the program believed NOT RECORDED; true, to both racks and all other parts: part 11.04, hand 9.00 mm (80 = that or more). ' + SPAN):
            self.assertIn(line, text.getvalue().splitlines())
        text = io.StringIO()
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(J, 'judge', return_value=dict(res, rack_refuses=True)), mock.patch.object(sys, 'argv', ['x']), contextlib.redirect_stdout(text): J.main(['x', folder, os.path.join(folder, 'out.json')])
        self.assertIn('distances in leg1: the program calculated with the smaller distance of planner and picture for each side (the planner alone: record of the rack check) part to shelf / divider / opposite wall 34.28 / 26.69 / 27.39, hand 149.40 mm; true, ', text.getvalue()); self.assertNotIn('the program believed', text.getvalue())

    def test_7_depth(self): self.breaks(7, 'part short', 'part short for a moment', 'refused at once', 'refused', 'short standstill', 'without rows of leg2')
    def test_8_computing_time(self): self.breaks(8, 'late: None', 'late: left out', 'take-over late: None', 'take-over late: left out', 'late', 'leg law late', 'mark', 'take-over law too long', 'computing time below 0', 'computing time of a head picture below 0', 'computing time of the take-over law below 0', 'computing time 0', 'computing time of a head picture 0', 'computing time of the take-over law 0', 'all computing times 0', 'no time of the take-over law', 'no times of the head pictures', 'together over the slot', 'over its slot, not marked', 'no computing time', 'computing time missing', 'computing time is no number', 'time of a head picture is no number')
    def test_8_the_slot_is_that_of_setting_or_program(self):
        """The slot length that a calculation names in the log has to be the one of the settings or the fixed one: 500 s in a slot of 1000 s would not be late. Missing, unknown or different: NO WORD with both numbers. Late even so: NOT PASSED."""
        name, four = '8 no late computing time, exact mode', '4 wrist within 3 mm of the played target'; say = 'slot of %s: %s in the log, %s by setting or program'
        for fault, why in {'slot 1000 s': say % ('nominal plan', '1000 s', '6 s'), 'slot 0.4 ms longer': say % ('nominal plan', '6.0004 s', '6 s'), 'slot not recorded': say % ('nominal plan', 'NOT RECORDED', '6 s'), 'slot nan': say % ('nominal plan', 'NO SLOT (nan)', '6 s'), 'slot true': say % ('nominal plan', 'NO SLOT (True)', '6 s'), 'slot of two numbers': say % ('nominal plan', 'NO SLOT ([6.0, 6.0])', '6 s'), 'unknown calculation without a slot': say % ('something new', 'NOT RECORDED', 'NOT KNOWN'), 'slot of the take-over law 5 s': say % ('leg law of the take-over', '5 s', '0.5 s'),
                           'unknown calculation': say % ('something new', '1 s', 'NOT KNOWN'), 'slot setting left out': say % ('correction, leg 1', '1 s', 'NOT RECORDED'), 'slot setting nan, slot nan': say % ('correction, leg 1', 'NO SLOT (nan)', 'NOT RECORDED')}.items():
            with self.subTest(fault):
                r = self.at_the_end(fault); no = {name: why, **({four: 'the played rows are not the whole plan: leg1: planned end NOT RECORDED'} if fault.startswith('slot setting') else {})}      # without the slot of the correction the planned end of leg 1 is not known, so 4 has no word, too
                self.assertEqual({k: v for k, v in r['criteria'].items() if v is not True}, dict.fromkeys(no)); self.assertEqual(r['no_word'], no); self.assertIs(r['all'], False)
        for fault in ('slot 1000 s, computing time 1001 s', 'slot not recorded, computing time 7 s', 'take-over law with two numbers', 'no time of the take-over law'):      # late even so, or no time at all: NOT PASSED, no softer word
            with self.subTest(fault): r = self.at_the_end(fault); self.assertIs(r['criteria'][name], False); self.assertNotIn(name, r['no_word'])
        self.assertEqual(self.good['other_slots'], [])
        # by hand, the slots of run f2 and of the runs up to f1
        f2 = dict(slots=dict(W_ESTIMATE_TICKS=1000, CORRECT_TICKS=1500, CORRECT_LEG2_TICKS=1000), before_stage1_s=6., late_picture=dict(setting=dict(check_s=2.5, shift_mm=5., turn_deg=6.))); law = {'leg law of the take-over': .5}
        self.assertEqual(J.slots_of(f2), {**self.SLOT, **law, 'correction, leg 1': 1.5, 'stage 1 row check': 2.5, 'wrist estimate, late picture': 1., 'part to hand in the late picture': 2.5}); self.assertEqual(J.slots_of(dict(f2, before_stage1_s=7.)), {**J.slots_of(f2), 'nominal plan': 7., 'leg law table of stage 1': 7.}); self.assertEqual(J.slots_of(dict(slots=dict(f2['slots'], CORRECT_TICKS=1000))), {**self.SLOT, **law, 'wrist estimate, late picture': 1.})
        for bad in (float('nan'), 'x', [1., 2.], True):      # a setting that is no single number is none: NO WORD, and no error of the judge
            with self.subTest(setting=bad): got = J.slots_of(dict(slots=dict(f2['slots'], CORRECT_TICKS=bad), before_stage1_s=bad, late_picture=dict(setting=dict(check_s=bad)))); self.assertEqual([got[n] for n in ('correction, leg 1', 'nominal plan', 'leg law table of stage 1', 'stage 1 row check', J.ROOM_JOB)], [None] * 5); self.assertEqual(got['correction, leg 2'], 1.)

    def test_8_every_calculation_of_the_driver_has_its_slot(self):
        """Read from the text of the driver: each name that it gives to a calculation is one of slots_of, and slots_of knows no other than these, the rest pose and the take-over law. With the movement of the part on refuse a finished run has to hold the distance to the hand, too."""
        from . import run_b_live as RL
        with open(RL.__file__) as f: names = {n % leg if '%d' in n else n for n in re.findall(r"self\._submit\('([^']+)'", f.read()) for leg in (1, 2)}
        late = dict(late_picture=dict(setting=dict(check_s=2.5, shift_mm=5., turn_deg=6.))); self.assertGreater(len(names), 9); self.assertEqual(set(J.slots_of(late)), names | {J.REST_JOB, J.LAW_JOB}); self.assertEqual(J.slots_of(late)[J.ROOM_JOB], 2.5); self.assertNotIn(J.ROOM_JOB, J.slots_of({}))
        one, eight = '1 named end that fits the state, no error of the program', '8 no late computing time, exact mode'; r = self.at_the_end('movement refuse, distance to the hand calculated'); self.assertEqual((r['other_slots'], r['missing_in_the_record']), ([], [])); self.assertEqual((r['criteria'][one], r['criteria'][eight]), (True, True))
        r = self.at_the_end('movement refuse, distance to the hand in 6 s'); self.assertEqual(r['other_slots'], ['slot of part to hand in the late picture: 6 s in the log, 2.5 s by setting or program']); self.assertEqual((r['criteria'][one], r['criteria'][eight]), (True, None))
        r = self.at_the_end('movement refuse, no distance to the hand'); self.assertEqual(r['missing_in_the_record'], [J.ROOM_JOB]); self.assertEqual((r['criteria'][one], r['criteria'][eight]), (False, True)); self.assertNotIn(J.ROOM_JOB, self.good['missing_in_the_record'])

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
        self.breaks(10, 'no row check', 'row check without the header', 'row check: part_wall no number', 'row check: part_shelf no number'); own = '10 part inside the range that was checked for stage 1'
        for fault, why in (('turn: no number', 'the turn of the part that'), ('turn: angle no number', 'the turn of the part that'), ('first estimate: no number', 'the first estimate of the part pose')):
            r = self.at_the_end(fault); self.assertIs(r['criteria'][own], None, fault); self.assertIs(r['all'], False); self.assertEqual([k for k, v in r['criteria'].items() if not v], (['0 valid: settings of the run as registered'] if fault.startswith('turn') else []) + [own]); self.assertTrue([z for z in self.printed(r) if z.startswith('10 ') and 'NO WORD (so the run has not passed): ' + why in z])
        other = dict(axis=[0., 0., 1.], point_m=[.15, .05, 0.], deg=[2.9, 6.], shift_m=-.001, source='own_pictures:' + '4' * 64); from .run_b_assembly import turned; W = np.eye(4); P = part_points(); far = lambda pose, turn: J.checked_range(W, W, [pose], P, turn)[0]['farthest_point_mm']
        for a in (0., 2.9, 5.): self.assertLess(far(turned(W, a, other), other), .3)
        self.assertGreater(far(turned(W, 5., other), J.TURN_UP_TO_F1), 5.); self.assertGreater(far(turned(W, 5., J.TURN_UP_TO_F1), other), 5.)              # a turn about another line than the checked one is noticed
        with tempfile.TemporaryDirectory() as folder:                                       # the turn that the log names counts, not the old numbers
            self.record(folder); f = os.path.join(folder, 'insert_log.json'); x = json.load(open(f)); x['run_b']['held_part'] = 'part_S15'; x['run_b']['turn'] = dict(other, deg=[2.9, 5.])
            with open(f, 'w') as g: json.dump(x, g)
            self.assertEqual(J.judge(folder)['range_in_stage1']['turn_checked_deg'], 5.)
        from .run_b_assembly import turned                                                  # late picture before stage 1: the range counts from that picture and its pose; the part has turned by 6.5 deg at 0.5 s, before it
        with tempfile.TemporaryDirectory() as folder:
            self.record(folder, 'in the hand turned by 6.5, also in the first row of leg 1'); f = os.path.join(folder, 'insert_log.json'); base = open(f).read(); own = '10 part inside the range that was checked for stage 1'; W1 = np.array(json.loads(base)['run_b']['first_estimate']); W2 = turned(W1, 6.5, J.TURN_UP_TO_F1).tolist(); setting = dict(check_s=2.5, shift_mm=5., turn_deg=6.)
            def told(late, first, job=True):
                x = json.loads(base); x['run_b'].update(late_picture=late, first_estimate=first, held_part='part_S15')
                if job: x['run_b']['jobs'].append(dict(x['run_b']['jobs'][0], name='wrist estimate, late picture', t_start=300.))
                with open(f, 'w') as g: json.dump(x, g)
                return J.judge(folder)
            r = told(dict(setting=setting, t_picture=.7, W=W2), W2); v = r['range_in_stage1']; self.assertTrue(r['criteria'][own], v); self.assertLess(v['value']['turn_deg'], .01); self.assertEqual((v['age_at_the_start_s'], v['picture'], r['stage1_body_mm']['since'], v['error_of_the_estimate_mm']), (.3, 'late', 'late picture', 0.)); self.assertEqual(r['missing_in_the_record'], []); self.assertIn(.7, r['estimates_without_their_picture'])
            r = told(dict(setting=setting, t_picture=.7, W=W2), W1.tolist()); self.assertIn('no accepted pose', r['invalid']); self.assertEqual(r['range_in_stage1']['picture'], 'first')      # the log has a late pose, but the run went on with another one
            self.assertFalse(told(dict(setting=setting, t_picture=.2, W=W2), W2)['criteria'][own])                                        # a picture before the part turned does not show that pose
            for late in (dict(setting=setting, t_picture=.7), dict(setting='off'), None): r = told(late, W1.tolist()); self.assertFalse(r['criteria'][own]); self.assertEqual((r['range_in_stage1']['picture'], r['range_in_stage1']['age_at_the_start_s'], r['stage1_body_mm']['since'], 'no accepted pose' in r.get('invalid', '')), ('first', 1., 'plan', bool(late) and late['setting'] != 'off'))      # no accepted late pose: the first picture counts, and with the setting on the run is INVALID
            self.assertEqual(told(dict(setting=setting, t_picture=.7, W=W2), W2, job=False)['missing_in_the_record'], ['wrist estimate, late picture']); self.assertEqual(told(dict(setting='off'), W1.tolist(), job=False)['missing_in_the_record'], [])
            for late, first, words, no in ((dict(setting=setting, t_picture=.7, W=W2), W2, 'part in the hand from the late wrist picture to the start of leg 1: error of that estimate against the true pose (reported) 0.00 mm; turn_deg', 'late picture: the setting is on'),
                                           (dict(setting=setting), W1.tolist(), 'late picture: the setting is on and stage 1 was played', 'from the late wrist picture'), (None, W1.tolist(), 'part in the hand from the first wrist picture to the start of leg 1: error of', 'late picture: the setting is on')):
                told(late, first)
                with contextlib.redirect_stdout(io.StringIO()) as out: J.main(['x', folder, os.path.join(folder, 'out_%s.json' % words[:7].strip() + str(late is None))])
                self.assertIn(words, out.getvalue()); self.assertNotIn(no, out.getvalue()); self.assertIn('INVALID RUN: the settings are not those of the registration: no registration given', out.getvalue()); self.assertIn('body motion since the ' + ('late picture' if 'W' in (late or {}) else 'plan'), out.getvalue())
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
        for fault in self.NO_NUMBER:
            with self.subTest(fault), self.assertRaisesRegex(ValueError, 'trajectory.npz has positions that are not finite'): self.judge(fault)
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
            self.assertEqual((self.good['wrist_pictures'], self.good['estimates_without_their_picture']), ([dict(picture='later', t_picture=3.002, same_as_at_the_fit=False)], ['first', 1., 4.]))              # nothing saved: said, not hidden
            log['run_b']['first_estimate'] = None; live = mock.Mock(shots=shots); live._save_pictures = lambda d: RunBLive._save_pictures(live, d); self.assertEqual(RunBLive.save_pictures(live, folder), 2)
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
        self.source = 'S13'; other = self.passes(); self.assertEqual(other['held_part'], 'part_S13');  self.assertEqual(flat(other).replace('part_S13', 'part_S15'), flat(self.good))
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
                if not text: r = self.at_the_end(); self.assertEqual(([k for k, v in r['criteria'].items() if not v], r['invalid']), (['0 valid: settings of the run as registered'], 'no registration given to the evaluation')); continue      # the part is right; what is missing are the settings of the younger log
                with self.assertRaisesRegex(ValueError, text): self.at_the_end()
        self.assertIn('edge_window', J.SINCE_F2)      # written out: a loop over the list itself does not see a name that is missing in it
        for young in J.SINCE_F2:      # a log that is younger than f1 names the held part; one up to f1 does not have the place
            for logged, text in ((dict(held_part=None), 'held part: NOT NAMED in the log'), (dict(held_part='part_S15'), '')):
                with self.subTest(young=young, logged=logged), mock.patch.object(type(self), 'drift', {}), mock.patch.object(type(self), 'logged', dict(logged, **{young: dict(J.TURN_UP_TO_F1) if young == 'turn' else 1. if young == 'before_stage1_s' else dict(setting='off') if young == 'late_picture' else '1'})):
                    self.source, self.says = 'S15', {}
                    if not text:      # nothing but the settings is missing: a log of the newer kind names them
                        r = self.at_the_end(); self.assertEqual(([k for k, v in r['criteria'].items() if not v], r['invalid']), (['0 valid: settings of the run as registered'], 'no registration given to the evaluation')); continue
                    with self.assertRaisesRegex(ValueError, text): self.at_the_end()
        self.assertNotIn('held_part', self.first_log()); self.fine(self.good)
        for says, text in ((dict(order='S13'), 'S13 in order.json, S15 in config.json'), (dict(order=None), 'None in order.json'), (dict(order='S14', config='S14'), 'the part of S13 or S15 \\(got S14'), (dict(order='S07', config='S07'), 'got S07'), (dict(order=None, config=None), 'got None'), (dict(order='D01', config='D01'), 'got D01')):
            with self.subTest(says), self.assertRaisesRegex(ValueError, text): self.source, self.says = 'S15', says; self.judge()
        del self.source, self.says

    def first_log(self):
        with tempfile.TemporaryDirectory() as folder:
            self.record(folder)
            with open(os.path.join(folder, 'insert_log.json')) as f: return json.load(f)['run_b']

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
