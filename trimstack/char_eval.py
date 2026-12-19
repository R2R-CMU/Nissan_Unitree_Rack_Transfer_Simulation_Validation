"""Evaluation-only truth for the loaded locomotion characterisation (TRIM_CHAR). Development; gate pending.

The policy never imports this module. It reads simulator truth (pelvis, part, wrist, contacts) at the policy's own
event ticks, and the nominal rack footprints from scene.json. Nothing here feeds a command.
A run is INVALID if the truth pelvis comes within CLEAR_M of a rack footprint during the segment or hold, and REJECTED
if the left arm touches the part or a rack. Both flags are reported; the run folder is never deleted.
"""
import json
import math
import os
from pathlib import Path

import numpy as np
import mujoco as mj

from .char_schedule import parse

DRIFT_MM = 5.
DRIFT_DEG = 3.
CLEAR_M = 1.5
DROP_Z_M = 0.20          # part centre below this height counts as dropped (carried part sits near hand height)


def _yaw(q):
    w, x, y, z = q
    return math.atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z))


def _wrap(a):
    return (a + math.pi) % (2. * math.pi) - math.pi


def footprints(root):
    """Nominal rack footprints (xmin, xmax, ymin, ymax, id) from the scene layout. Evaluation only."""
    scene = json.loads(Path(root, 'scene.json').read_text())
    out = []
    for r in scene['racks']:
        px, py, _ = r['pos']
        sx, sy, _ = r['size']
        out.append((px - sx / 2., px + sx / 2., py - sy / 2., py + sy / 2., r['id']))
    return out


def _drift(ref, now):
    """Drift of the part relative to the wrist against a reference snapshot: wrist-axis displacement (mm),
    magnitude (mm), and the rotation vector of the in-hand orientation change (deg, reference axes)."""
    from scipy.spatial.transform import Rotation
    dp = (now['rel_p'] - ref['rel_p']) * 1000.
    rot = Rotation.from_matrix(ref['rel_R'].T @ now['rel_R']).as_rotvec()
    return dp, float(np.linalg.norm(dp)), np.degrees(rot)


def _dist_rect(x, y, rect):
    dx = max(rect[0] - x, 0., x - rect[1])
    dy = max(rect[2] - y, 0., y - rect[3])
    return math.hypot(dx, dy)


class CharEval:
    def __init__(self, m, root, schedule, part_body, hand_body, fixture_bodies):
        self.m = m
        self.schedule = schedule
        self.spec = parse(schedule)
        self.pelvis = m.body('pelvis').id
        self.part = part_body
        self.hand = hand_body
        self.fixture = set(fixture_bodies)
        self.stand = os.environ.get('TRIM_CHAR_STAND', '0') == '1'   # stand-still mode: no locomotion, so the clearance rule is N/A
        self.robot_bodies = set(b for b in range(m.nbody) if int(m.body_rootid[b]) == self.pelvis)
        self.rack_hits = []
        self.rack_seen = set()
        self.racks = footprints(root)
        left_bodies = [b for b in range(m.nbody) if m.body(b).name.startswith('left_') and m.body_rootid[b] == self.pelvis
                       and any(w in m.body(b).name for w in ('shoulder', 'elbow', 'wrist', 'hand'))]   # arm only, as carry_eval
        self.left_geoms = set(int(i) for i in range(m.ngeom) if int(m.geom_bodyid[i]) in set(left_bodies))
        self.events = []
        self.start = None
        self.end = None
        self.hold = None
        self.active = False
        self.rows = []
        self.visual = []
        self.kin = []
        self.at_start = None
        self.watch = False
        self.bo_ref = None
        self.pre = []
        self.series = []
        self.creep = []
        self.hand_act = [i for i in range(m.nu) if 'right_hand_' in m.joint(m.actuator_trnid[i, 0]).name]
        self.hand_rows = []
        self.contacts = []
        self.static = None
        self.drop_phase = None
        self.left_hits = []
        self.drop_t = None
        self.reach = None
        self.clear_min = float('inf')
        self.yaw_unwrapped = None
        self.yaw_last = None
        self.left_seen = set()

    def _snap(self, d):
        w = d.xmat[self.hand].reshape(3, 3)
        p = d.xpos[self.pelvis]
        return dict(t=float(d.time), x=float(p[0]), y=float(p[1]), yaw=float(_yaw(d.qpos[3:7])),
                    rel_p=w.T @ (d.xpos[self.part] - d.xpos[self.hand]), rel_R=w.T @ d.xmat[self.part].reshape(3, 3),
                    part_z=float(d.xpos[self.part][2]), part_xpos=d.xpos[self.part].copy(), wrist_R=w.copy())

    def event(self, name, k, d):
        """Called with the policy's event at the tick it is reported (pre-step state)."""
        self.events.append(dict(k=int(k), t=round(float(d.time), 4), name=name))
        if name == 'Char back-out start':
            self.watch = True
            self.bo_ref = self._snap(d)
        if name == 'Char back-out complete':
            self.reach = self._snap(d)
        elif name == 'Char segment start':
            self.start = self._snap(d)
            self.active = True
            # Both ranges at the segment start: the policy's visual range (last back-out fit) and the truth footprint distance.
            seen = [v['range_est'] for v in self.visual if v.get('range_est') is not None]
            self.at_start = dict(visual_range_m=seen[-1] if seen else None,
                                 truth_dist_to_rack_m=round(min(_dist_rect(self.start['x'], self.start['y'], r) for r in self.racks), 4))
        elif name in ('Char segment complete', 'Char segment stalled'):
            self.end = self._snap(d)
        elif name == 'Char hold complete':
            self.hold = self._snap(d)

    def visual_fix(self, k, d, est):
        """The policy's visual estimate against truth at the same tick (evaluation only)."""
        self.visual.append(dict(k=int(k), t=round(float(d.time), 4), in_view=bool(est.get('in_view')),
                                range_est=est.get('range'), y_est=est.get('y'), heading_est=est.get('heading'),
                                truth_x=round(float(d.xpos[self.pelvis][0]), 4), truth_y=round(float(d.xpos[self.pelvis][1]), 4),
                                truth_yaw=round(float(_yaw(d.qpos[3:7])), 4)))

    def packet(self, k, d, packet):
        if 'char_visual' in packet:
            self.visual_fix(k, d, packet['char_visual'])
        carry = packet.get('carry')
        ev = carry.get('event') if isinstance(carry, dict) else None
        if ev and (str(ev).startswith('Char') or str(ev) == 'failed characterisation'):
            self.event(ev, k, d)

    def tick(self, k, d):
        """After each physics step in a characterisation run."""
        if k % 100 == 0:   # 0.1 s truth pose series for the realised pelvis-frame velocity (evaluation only)
            p = d.xpos[self.pelvis]
            self.kin.append((round(float(d.time), 4), float(p[0]), float(p[1]), float(_yaw(d.qpos[3:7])), float(p[2])))
        g = d.contact.geom
        for a, b in g:
            a, b = int(a), int(b)
            pa, pb = int(self.m.geom_bodyid[a]), int(self.m.geom_bodyid[b])
            if self.stand and self.watch and ((pa in self.robot_bodies and pb in self.fixture) or (pb in self.robot_bodies and pa in self.fixture)):
                key = (min(a, b), max(a, b))
                if key not in self.rack_seen:
                    self.rack_seen.add(key)
                    self.rack_hits.append(dict(k=int(k), t=round(float(d.time), 4), geom_a=self.m.geom(a).name, geom_b=self.m.geom(b).name))
            for ga, gb, bb in ((a, b, pb), (b, a, pa)):
                if ga in self.left_geoms and (bb == self.part or bb in self.fixture):
                    key = (ga, bb)
                    if key not in self.left_seen:          # one record per geom pair, first tick
                        self.left_seen.add(key)
                        self.left_hits.append(dict(k=int(k), t=round(float(d.time), 4), geom=self.m.geom(ga).name,
                                                   other=self.m.body(bb).name))
        if self.watch and not self.active and k % 100 == 0 and self.bo_ref is not None:
            # drift from back-out start, 0.1 s samples (evaluation only)
            n = self._snap(d)
            dp, mag, rv = _drift(self.bo_ref, n)
            self.pre.append((round(float(d.time), 3), round(float(mag), 3), [round(float(v), 3) for v in dp], [round(float(v), 3) for v in rv]))
        if self.watch and not self.active and self.drop_t is None and float(d.xpos[self.part][2]) < DROP_Z_M:
            self.drop_t = round(float(d.time), 4)           # drops during back-out and settle (evaluation only)
            self.drop_phase = 'back-out or settle'
        if not self.active:
            return
        s = self._snap(d)
        if k % 100 == 0:
            self._creep_log(k, d, s)
        yaw_now = s['yaw']
        if self.yaw_last is None:
            self.yaw_unwrapped = yaw_now
        else:
            self.yaw_unwrapped += _wrap(yaw_now - self.yaw_last)
        self.yaw_last = yaw_now
        dist = min(_dist_rect(s['x'], s['y'], r) for r in self.racks)
        self.clear_min = min(self.clear_min, dist)
        drift_mm = drift_deg = 0.
        if self.start is not None:
            drift_mm = float(np.linalg.norm(s['rel_p'] - self.start['rel_p']) * 1000.)
            drift_deg = float(np.degrees(np.arccos(np.clip((np.trace(self.start['rel_R'].T @ s['rel_R']) - 1.) * .5, -1., 1.))))
        dp_w, mag_w, rv_w = _drift(self.start, s) if self.start is not None else (np.zeros(3), 0., np.zeros(3))
        self.series.append((round(float(d.time), 3), round(float(mag_w), 3), [round(float(v), 3) for v in dp_w], [round(float(v), 3) for v in rv_w]))
        if self.drop_t is None and s['part_z'] < DROP_Z_M:
            self.drop_t = round(float(d.time), 4)
            self.drop_phase = 'segment or hold'
        self.rows.append((round(float(d.time), 4), s['x'], s['y'], self.yaw_unwrapped, dist, drift_mm, drift_deg, s['part_z']))

    def _static_frame(self, d):
        """Evaluation only: right hand link positions in the wrist frame (mm), at the segment start."""
        w = d.xmat[self.hand].reshape(3, 3)
        out = {}
        for b in range(self.m.nbody):
            name = self.m.body(b).name
            if name.startswith('right_hand_'):
                out[name] = [round(float(v), 2) for v in w.T @ (d.xpos[b] - d.xpos[self.hand]) * 1000.]
        return out

    def _creep_log(self, k, d, s):
        """Evaluation only, 0.1 s: part creep in the wrist frame and in world, gravity in the wrist frame, per-link contacts."""
        if self.static is None:
            self.static = self._static_frame(d)
        g_h = s['wrist_R'].T @ np.array([0., 0., -1.])
        dp_h = (s['rel_p'] - self.start['rel_p']) * 1000.
        dp_w = (s['part_xpos'] - self.start['part_xpos']) * 1000.
        self.creep.append(dict(t=round(float(d.time), 3), dp_hand_mm=[round(float(v), 3) for v in dp_h],
                               dp_world_mm=[round(float(v), 3) for v in dp_w], g_hand=[round(float(v), 4) for v in g_h]))
        self._contact_log(d)
        self.hand_rows.append(dict(t=round(float(d.time), 3), f=[round(float(d.actuator_force[i]), 4) for i in self.hand_act],
                                   c=[round(float(d.ctrl[i]), 4) for i in self.hand_act],
                                   q=[round(float(d.qpos[self.m.jnt_qposadr[self.m.actuator_trnid[i, 0]]]), 4) for i in self.hand_act]))

    def _contact_log(self, d):
        """Evaluation only: normal and tangential force, friction ratio and slip for each part-to-right-hand contact."""
        m = self.m
        f6 = np.zeros(6); v6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            b1 = int(m.geom_bodyid[c.geom1]); b2 = int(m.geom_bodyid[c.geom2])
            hb = b2 if b1 == self.part else (b1 if b2 == self.part else None)
            if hb is None or not (hb == self.hand or m.body(hb).name.startswith('right_hand_')):   # palm geoms sit on the wrist yaw body
                continue
            mj.mj_contactForce(m, d, i, f6)
            fn = abs(float(f6[0])); ft = float(np.hypot(f6[1], f6[2])); mu = float(c.friction[0])
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, self.part, v6, 0)
            vp = v6[3:] + np.cross(v6[:3], c.pos - d.xipos[self.part])
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, hb, v6, 0)
            vh = v6[3:] + np.cross(v6[:3], c.pos - d.xipos[hb])
            rel = vp - vh
            R = np.asarray(c.frame, float).reshape(3, 3)
            slip = float(np.hypot(rel @ R[1], rel @ R[2])) * 1000.
            wrist = d.xmat[self.hand].reshape(3, 3)
            self.contacts.append(dict(t=round(float(d.time), 3), link=m.body(hb).name, fn=round(fn, 4), ft=round(ft, 4),
                                      pos_hand_mm=[round(float(v), 2) for v in wrist.T @ (c.pos - d.xpos[self.hand]) * 1000.],
                                      normal_hand=[round(float(v), 4) for v in (-1. if b1 == self.part else 1.) * (wrist.T @ R[0])],
                                      mu=round(mu, 3), ratio=round(ft / (mu * fn), 4) if fn > 1e-9 else None,
                                      slip_mm_s=round(slip, 4), solref=[round(float(x), 5) for x in c.solref],
                                      solimp=[round(float(x), 4) for x in c.solimp]))

    def _hand_summary(self):
        """Evaluation only: per right-hand joint, actuator force against the joint actuator force range (jnt_actfrcrange),
        command against the control range where it is limited, and the joint against both joint limits."""
        m = self.m; rows = self.hand_rows
        res = []
        for n, i in enumerate(self.hand_act):
            jid = int(m.actuator_trnid[i, 0])
            lim = float(np.max(np.abs(m.jnt_actfrcrange[jid]))) if m.jnt_actfrcrange[jid][1] > 0 else None
            lo, hi = [float(v) for v in m.jnt_range[jid]]
            f = np.array([r['f'][n] for r in rows]) if rows else np.zeros(1)
            c = np.array([r['c'][n] for r in rows]) if rows else np.zeros(1)
            q = np.array([r['q'][n] for r in rows]) if rows else np.zeros(1)
            res.append(dict(name=m.joint(jid).name, force_limit=None if lim is None else round(lim, 3),
                            force_absmax=round(float(np.abs(f).max()), 3),
                            sat_frac_98pct=None if lim is None else round(float(np.mean(np.abs(f) >= 0.98 * lim)), 3),
                            ctrl_min=round(float(c.min()), 4), ctrl_max=round(float(c.max()), 4),
                            joint_range=[round(lo, 3), round(hi, 3)],
                            q_at_upper_frac=round(float(np.mean(np.abs(q - hi) < 2e-3)), 3),
                            q_at_lower_frac=round(float(np.mean(np.abs(q - lo) < 2e-3)), 3)))
        return res

    def report(self, reason):
        rows = np.asarray(self.rows, float) if self.rows else np.zeros((0, 8))
        out = dict(scope='Evaluator-side truth for the loaded locomotion characterisation. Development; gate pending. '
                         'No command depends on this file.', schedule=self.schedule, kind=self.spec['kind'],
                   gate_mm=DRIFT_MM, gate_deg=DRIFT_DEG, clearance_m=CLEAR_M, stop=reason,
                   back_out=dict(reached=self.reach is not None,
                                 t_reach=None if self.reach is None else round(self.reach['t'], 4)))
        end = self.end if self.end is not None else self.hold
        if self.start is not None and end is not None:
            s0, s1 = self.start, end
            dx, dy = s1['x'] - s0['x'], s1['y'] - s0['y']
            fx, fy = math.cos(s0['yaw']), math.sin(s0['yaw'])
            fwd = dx * fx + dy * fy
            lat = -dx * fy + dy * fx
            # Unwrapped truth yaw at the last tick of the segment and hold, relative to the segment start.
            dyaw = float(self.rows[-1][3] - s0['yaw']) if self.rows else 0.
            seg_end_t = self.end['t'] if self.end is not None else s1['t']
            outcome = 'complete' if any(e['name'] == 'Char segment complete' for e in self.events) else \
                      ('stalled' if any(e['name'] == 'Char segment stalled' for e in self.events) else 'unknown')
            out['segment'] = dict(outcome=outcome, t_start=round(s0['t'], 4), t_end=round(seg_end_t, 4),
                                  duration_s=round(seg_end_t - s0['t'], 4),
                                  forward_m=round(fwd, 4), lateral_m=round(lat, 4), translation_m=round(math.hypot(fwd, lat), 4),
                                  dyaw_deg=round(math.degrees(dyaw), 3),
                                  commanded_deg=None if self.spec['kind'] != 'turn' else round(math.degrees(self.spec['angle']), 3))
        if rows.size:
            seg = rows
            out['drift'] = dict(max_mm=round(float(seg[:, 5].max()), 3), max_deg=round(float(seg[:, 6].max()), 3),
                                end_mm=round(float(seg[-1, 5]), 3), end_deg=round(float(seg[-1, 6]), 3),
                                within_gate=bool(seg[:, 5].max() <= DRIFT_MM and seg[:, 6].max() <= DRIFT_DEG))
            out['drop_t'] = self.drop_t
            out['drop_phase'] = self.drop_phase
            out['clearance_min_m'] = round(float(self.clear_min), 4)
        else:
            out['drop_t'] = None
        vis = [v for v in self.visual if v['in_view'] and v['y_est'] is not None and self.start is not None
               and v['t'] >= self.start['t']]
        if vis:
            err = np.array([v['y_est'] - v['truth_y'] for v in vis])
            out['visual_lateral'] = dict(n=len(vis), mean_err_m=round(float(err.mean()), 4),
                                         max_abs_err_m=round(float(np.abs(err).max()), 4))
        else:
            out['visual_lateral'] = dict(n=0)
        reasons = []
        if self.left_hits:
            reasons.append('left-arm contact with part or rack')
        if self.stand:
            if self.rack_hits:
                reasons.append('robot-rack contact during stand')
        elif self.rows and self.clear_min < CLEAR_M:
            reasons.append('truth pelvis closer than %.2f m to a rack footprint' % CLEAR_M)
        if self.start is None or self.end is None:
            reasons.append('no completed segment (back-out or segment did not finish)')
        out['status'] = 'REJECTED' if self.left_hits else ('INVALID' if reasons else 'VALID')
        out['invalid_reasons'] = reasons
        out['left_arm_contacts'] = self.left_hits[:20]
        out['events'] = self.events
        out['at_segment_start'] = self.at_start
        def _at_1s(samples, t0):
            picks = []
            for t, mag, dp, rv in samples:
                if abs((t - t0) - round(t - t0)) < 0.05 and round(t - t0) >= 0:
                    picks.append(dict(t_rel_s=round(t - t0, 1), drift_mm=mag, dx_mm=dp[0], dy_mm=dp[1], dz_mm=dp[2],
                                      rot_deg=rv))
            return picks
        out['drift_series_1s'] = _at_1s(self.series, self.start['t']) if self.start is not None else []
        out['pre_segment_drift_1s'] = _at_1s(self.pre, self.bo_ref['t']) if self.bo_ref is not None else []
        # Policy visual series (estimate against truth at each packet), for diagnosis and the lateral comparison.
        out['visual_series'] = self.visual
        out['creep'] = self.creep
        out['clearance_rule'] = ('N/A: no locomotion; rack-contact check instead' if self.stand else
                                 'truth pelvis >= %.2f m from rack footprints (segment and hold)' % CLEAR_M)
        out['rack_contacts'] = self.rack_hits[:20]
        out['rack_contact_pairs'] = len(self.rack_hits) if self.stand else None
        out['hand_actuators'] = self._hand_summary()
        out['hand_series'] = self.hand_rows
        out['contacts'] = self.contacts
        out['static_hand_mm'] = self.static
        gp = [int(g) for g in range(self.m.ngeom) if int(self.m.geom_bodyid[g]) == self.part]
        m = self.m
        out['solver'] = dict(impratio=float(m.opt.impratio), cone=int(m.opt.cone), noslip_iterations=int(m.opt.noslip_iterations),
                             iterations=int(m.opt.iterations), solver=int(m.opt.solver), timestep=float(m.opt.timestep),
                             part_geom_solref=[round(float(x), 5) for x in m.geom_solref[gp[0]]] if gp else None,
                             part_geom_solimp=[round(float(x), 4) for x in m.geom_solimp[gp[0]]] if gp else None,
                             part_geom_friction=[round(float(x), 4) for x in m.geom_friction[gp[0]]] if gp else None)
        out['env'] = {k: v for k, v in sorted(os.environ.items()) if k.startswith('TRIM_')}   # full launch environment
        # Realised pelvis-frame velocity from truth (0.1 s differences) against the commanded twist logged by the policy.
        cmd = {v['t']: (v.get('cmd_vx'), v.get('cmd_wz')) for v in self.visual}
        kin = []
        for (t0, x0, y0, h0, _), (t1, x1, y1, h1, _) in zip(self.kin[:-1], self.kin[1:]):
            dt = t1 - t0
            if dt <= 0:
                continue
            fx, fy = math.cos(h0), math.sin(h0)
            kin.append(dict(t=round(t1, 3), v_fwd=round(((x1 - x0) * fx + (y1 - y0) * fy) / dt, 4),
                            v_lat=round((-(x1 - x0) * fy + (y1 - y0) * fx) / dt, 4),
                            w_z=round(_wrap(h1 - h0) / dt, 4), cmd=cmd.get(round(t1, 3))))
        out['kinematics'] = kin
        return out
