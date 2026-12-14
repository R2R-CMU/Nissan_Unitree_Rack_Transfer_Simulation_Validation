"""Unloaded rack-to-rack navigation mission: S13 dock -> destination dock (DEST_SLOT) -> aisle start. Simulation only.

One controller process and one continuous plant; nothing is reset between legs.
  1. The existing S13 visual approach (approach.Approach, unchanged).
  2. Leave the S13 dock (head-depth step back), turn -90 deg, walk across to the destination
     front, turn +90 deg, then a visual approach to a destination opening (DestApproach).
  3. Leave the destination dock (head-depth step back), turn +90 deg, walk to the aisle start
     y, turn -90 deg, then re-anchor on the source rack at the start range.

Controller inputs are joint encoders, joint rates, pelvis gyro and accelerometer, and head depth
every 100 ms. Rack geometry comes from the design files (approach.xml, the S13 and destination observation
stances in reach.json and scene.json) and is used only as the reference for fits.
Truth (base pose, contacts, falls) is read only by the parent harness, for scoring.
"""
import argparse
import json
import multiprocessing as mp
import os
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np

from .approach import Approach, start_qpos
from .locomotion import LocoSkill, wrap, WALK_SPEED, FORWARD_LEAD, MOVE_TIMEOUT, BACK_SPEED, VIS_LEAD, VIS_LOST, SETTLE_GYRO, SETTLE_RATE, YAW_TOL
from .motion import observe_qpos
from .policy import Sample
from .unloaded import _model, _joint_set, _score, sonic
from .unloaded_dock import rack_front
from .vision import intrinsics

DEST_SLOT = 'D01'            # standing observe pose (base z 0.7842); D07 is a crouch unreachable from a walk
DEST_POST = 'target_post1_0'
SRC_POST = 'source_post1_0'
START = np.array([-1.45, 1.2725, 0.])       # aisle start pose (start_qpos nominal)
STEP_BACK_LEG1_M = .35                      # leave the S13 dock
STEP_BACK_LEG3_M = .18                      # round 9: step back only far enough to turn at the dock (visual stop)
STAND_S = 1.0                               # SONIC stand before the first primitive (as in loco_study)
ARM_RAMP_S = 1.0                            # arms return to the hanging zero pose before any leg move
CHECK_S = 1.0                               # start-pose visual check window
HALF_PI = np.pi / 2
GAP_MIN_M = .12                             # empty band that separates the two racks' front planes
GAP_BIN_M = .01
GAP_MIN_GROUP_M = .10                       # minimum width of the occupied group below the gap
GAP_LO, GAP_HI = -.80, .30                  # pelvis lateral window (same bounds as rack_front)
AISLE_HI = 0.                               # round 11: upper lateral bound for aisle fits (source rack on the right)
ACQ_RANGES_M = np.arange(.45, 1.66, .05)     # round 12: acquisition sweep (narrow windows); tracking is unreliable below about .45 m
TRACK_HALF_M = .08                          # round 12: narrow window around the tracked front range (rack_front uses +/-0.23)
STEP_VIS_RANGE_M = .80                      # round 12: visual step back from the dock to this tracked range
TURN_CMD_MIN = .10                          # round 12: a turn below the dead band (YAW_TOL) does not move; command at least this
CHECK_Y_M = .05                             # round 12: start-check y threshold, strictly inside the .075 success tolerance
CHECK_X_M = .05                             # round 12: start-check x skip and walk threshold (success tolerance .075; 5013 ended at .077). y keeps .075: sidesteps are unreliable in SONIC
CHECK_WALKS_MAX = 2                         # round 12: walk corrections per leg
CHECK_TURNS_MAX = 3                         # round 12: yaw turn corrections per leg (a turn stops inside YAW_TOL, so each may need repeating)
CHECK_YAW_M = .12                           # round 12: inside the .16 success tolerance; per-turn residual noise is about .05
                                            # residuals of .05-.07 were measured (round 11k/l), so .05 looped; final tolerance is .16
CORRECT_GAIN = .6                           # round 11: start correction walk commands 60 percent of the visual error (odometry stop overshoot)
AISLE_MIN_GROUP_M = .03                     # round 11: occupied groups narrower than this are noise at the aisle
TOL_XY, TOL_YAW = .075, .16                 # leg success tolerances (as approach_test)
EDGE_BAND_M = .08
POINTS_LAT_MAX = .28                         # _body_points clips pelvis lateral here                            # empty band beyond a single-group edge (fallback only)
ACQUIRE_RANGES = np.arange(.5, 1.65, .1)  # candidate rack-front distances for the first fit (m)
ACQUIRE_LATERAL_M = .5                       # looser lateral gate for the first fit only (m)
EARLY_STOP_M = .30                           # walk_to_y stops this far short of the odometry target
TURN_ACCEPT_RAD = .12                        # mission-level: a turn that times out in settle is accepted within this residual
MISSION_WALK_SPEED = .28                    # 0.20 stalled after the visual step back; 0.28 walked 2/2 (speed_test)                 # leg success tolerances (as approach_test)


def _body_points(d, depth, last_range):
    """Front-plane candidate points in the pelvis frame: the projection and gate of unloaded_dock.rack_front."""
    camera = d.cam('g1_head_rgb')
    K = intrinsics(depth.shape)
    v, u = np.nonzero((depth > .15) & (depth < 3.))
    z = depth[v, u]
    P = np.column_stack(((u - K[0, 2]) * z / K[0, 0], (K[1, 2] - v) * z / K[1, 1], -z))
    P = P @ camera.xmat.reshape(3, 3).T + camera.xpos
    ok = (P[:, 2] > -.50) & (P[:, 2] < .47) & (P[:, 1] < .28) & (P[:, 1] > -.79)
    ok &= (abs(P[:, 0] - last_range) < .23) & (P[:, 0] > .18)
    return P[ok, :2]


def gap_edge(e, hi=GAP_HI, min_group_m=0.):
    """Lateral face (pelvis frame, left positive) of the occupied group beside the empty band nearest the robot.

    Returns (edge or None, info). None when no band of at least GAP_MIN_M separates two occupied groups
    where the lower group spans at least GAP_MIN_GROUP_M. hi is the upper lateral bound of the window
    (round 11: 0.0 at the aisle, where the source rack front is always on the robot's right).
    """
    sel = e[(e > GAP_LO) & (e < hi)]
    if sel.size < 40:
        return None, dict(reason='too few front points', n=int(sel.size))
    edges = np.arange(GAP_LO, hi + GAP_BIN_M / 2, GAP_BIN_M)
    h, _ = np.histogram(sel, bins=edges)
    occ = h >= 5
    groups = []
    i, n = 0, len(occ)
    while i < n:
        if occ[i]:
            j = i
            while j + 1 < n and occ[j + 1]:
                j += 1
            if (j - i + 1) * GAP_BIN_M >= min_group_m:      # round 11 aisle: ignore specks at the occupancy threshold
                groups.append((i, j))
            i = j + 1
        else:
            i += 1
    cands = []
    for k in range(len(groups) - 1):
        lo_g, hi_g = groups[k], groups[k + 1]
        width = (hi_g[0] - lo_g[1] - 1) * GAP_BIN_M
        lower = (lo_g[1] - lo_g[0] + 1) * GAP_BIN_M
        if width >= GAP_MIN_M and lower >= GAP_MIN_GROUP_M:
            centre = edges[lo_g[1] + 1] + width / 2
            cands.append((abs(centre), k, width, lower))
    if not cands:
        # Single-group fallback: the other rack is outside the window, so the outer face of the top group must
        # have an empty band of EDGE_BAND_M before the window edge. Used only when no gap pair exists.
        if len(groups) == 1:
            a, b = groups[0]
            top = edges[b + 1]
            band = min(hi, POINTS_LAT_MAX) - top
            lower = (b - a + 1) * GAP_BIN_M
            if band >= EDGE_BAND_M and lower >= GAP_MIN_GROUP_M and top <= hi - EDGE_BAND_M:
                edge = float(np.max(sel[sel < top]))
                return edge, dict(single_edge=True, band_m=round(float(band), 3), lower_group_m=round(float(lower), 3),
                                  n=int(sel.size))
        return None, dict(reason='no gap', groups_m=[[round(float(edges[a]), 3), round(float(edges[b + 1]), 3)]
                                                    for a, b in groups])
    _, k, width, lower = min(cands)
    top = edges[groups[k][1] + 1]
    edge = float(np.max(sel[sel < top]))
    return edge, dict(gap_m=round(float(width), 3), lower_group_m=round(float(lower), 3), n=int(sel.size))


def rack_front_gap(m, d, depth, last_range, heading_bias, hi=GAP_HI, min_group_m=0.):
    """Distance and heading from unloaded_dock.rack_front, with the lateral edge taken at the gap.

    Both racks share the x=0 front plane, so rack_front's 99.9th-percentile edge can pick up the other
    rack when it falls inside the window. rack_front itself is not modified. Returns
    (distance, heading, edge, n, info) or None.
    """
    hit = rack_front(m, d, depth, last_range, heading_bias)
    if hit is None:
        return None
    b, a = float(hit[0]), float(hit[1])
    Q = _body_points(d, depth, last_range)
    mask = np.abs(Q[:, 0] * np.cos(a) - Q[:, 1] * np.sin(a) - b) < .0025
    e = Q[mask, 0] * np.sin(a) + Q[mask, 1] * np.cos(a)
    edge, info = gap_edge(e, hi, min_group_m)
    if edge is None:
        return None
    return b, a, edge, int(e.size), info


def tracked_front(m, d, depth, predicted, heading_bias, half=TRACK_HALF_M):
    """Rack-front plane inside a narrow window around a predicted range (round 12).

    The same line vote and plane fit as unloaded_dock.rack_front, with the range window narrowed from
    +/-0.23 m to +/-half around the predicted range, so a plane farther out cannot win the vote.
    Returns (distance, heading) or None.
    """
    mj.mj_kinematics(m, d)
    mj.mj_camlight(m, d)
    camera = d.cam('g1_head_rgb')
    K = intrinsics(depth.shape)
    v, u = np.nonzero((depth > .15) & (depth < 3.))
    z = depth[v, u]
    P = np.column_stack(((u - K[0, 2]) * z / K[0, 0], (K[1, 2] - v) * z / K[1, 1], -z))
    P = P @ camera.xmat.reshape(3, 3).T + camera.xpos
    ok = (P[:, 2] > -.50) & (P[:, 2] < .47) & (P[:, 1] < .28) & (P[:, 1] > -.79)
    ok &= (np.abs(P[:, 0] - predicted) < half) & (P[:, 0] > .18)
    Q = P[ok, :2]
    if len(Q) < 60:
        return None
    S = Q[::max(1, len(Q) // 5000)]
    best = (-1, None, None)
    for a in np.linspace(heading_bias - .105, heading_bias + .105, 29):
        x = S[:, 0] * np.cos(a) - S[:, 1] * np.sin(a)
        votes = np.bincount(np.clip(np.rint(300 * x).astype(int), 0, 750), minlength=751)
        k = int(np.argmax(votes))
        if votes[k] > best[0]:
            best = (votes[k], a, k / 300.)
    votes, a, b = best
    if a is None or votes < 40:
        return None
    for width in (.005, .0025, .002):
        mask = np.abs(S[:, 0] * np.cos(a) - S[:, 1] * np.sin(a) - b) < width
        group = S[mask]
        if len(group) < 40 or np.ptp(group[:, 1]) < .08:
            return None
        slope, inter = np.polyfit(group[:, 1], group[:, 0], 1)
        a = np.arctan(slope)
        b = float(inter * np.cos(a))
    return float(b), float(a)


def dest_dock_qualifies(root, slot):
    """True when the dock lies beyond the +y end post of the destination rack (the post the gap edge uses)."""
    m = _model(Path(root))
    post = m.geom(DEST_POST)
    return bool(observe_qpos(Path(root), slot)[1] > post.pos[1] + post.size[1])


class DestApproach(Approach):
    """Approach to a destination opening: Approach's tick logic, with the lateral reference from the gap edge."""

    def __init__(self, root, slot, weights, range0, y0):
        if not dest_dock_qualifies(root, slot):
            raise ValueError('Destination dock not qualified: ' + slot)
        # Approach's constructor accepts only S13; the S13 geometry it builds is overwritten here.
        super().__init__(root, 'S13', weights)
        self.slot = slot
        self.goal = observe_qpos(self.root, slot)
        post = self.m.geom(DEST_POST)
        self.edge_y = float(post.pos[1] + post.size[1])
        self.range = float(range0)
        self.bias = 0.
        self.acquired = False
        self.y = float(y0)
        self.info.update(slot=slot, dest_edge_y=self.edge_y)
        self.debug = None

    # Corridor fix (round 7): the approach braked 0.065 m early at 0.32 m/s and stopped about 0.08 m past the
    # goal. Creep at walking speed inside CREEP_ZONE_M, then brake 0.06 m before the goal (round 11).
    brake_lead = .06     # round 11: was .03. Stops overshot the goal by +0.013..+0.051 m (round 11f, 5 seeds); a
                         # transient +0.07 m put right_hand_index_1_link on target_row3_shelf (5 ms, seed 5).
    CREEP_ZONE_M = .25
    CREEP_VX = .20

    def _walk(self, obs):
        d, job = self.d, self.job
        R = sonic.rotation(d.qpos[3:7])
        yaw = np.arctan2(R[1, 0], R[0, 0]) + self.bias
        twist = np.zeros(3)
        if self.t >= .5 and self.halt is None:
            if self.t - self.last_seen > .3:
                self.reason = 'Rack lost'
            elif self.range < -self.goal[0] + self.brake_lead:
                self.stage = 'SONIC brake and settle'
                self.halt = self.t
            elif self.t >= 5.6:
                self.reason = 'Approach timeout'
            else:
                self.stage = 'SONIC visual approach'
                if self.range < -self.goal[0] + self.CREEP_ZONE_M:
                    vx = self.CREEP_VX
                else:
                    vx = min(.32, .15 + .45 * (self.range + self.goal[0] - .065))
                vy = np.clip(1.35 * (self.goal[1] - self.y), -.135, .135)
                twist = np.array([vx * np.cos(yaw) + vy * np.sin(yaw), vy * np.cos(yaw) - vx * np.sin(yaw),
                                  np.clip(-1.2 * yaw, -.32, .32)])
        self.last_twist = twist
        self.network.command(twist)
        self.info.update(twist=twist.tolist(), sonic_calls=self.network.tracker.calls,
                         plans=self.network.plans, heading_rad=float(yaw))
        if self.halt is not None and self.t - self.halt >= 1.45:
            if self.t - self.last_seen > .16:
                self.reason = 'Lost rack while settling'
            elif np.max(np.abs(obs.rates[:12])) < .2 and np.linalg.norm(obs.gyro) < .1:
                self._begin_transition()
            elif self.t - self.halt > 2.5:
                self.reason = 'Leg motion still above settle tolerance'

    def _begin_transition(self):
        """Unloaded destination dock: legs-only settle. The arms hold the walking posture.

        The S13 observe-pose arm path is not used here: for D01 it collides with target_row2_shelf
        (right_hand_index_1_link / pad_index). Approach's stance checks still apply: corridor (x/y within
        0.075 m), heading, height within 0.04 m and a recent rack estimate, with gyro and rates settled.
        """
        q = self._estimated_pose()
        err = q[:2] - self.goal[:2]
        yaw = sonic.rotation(q[3:7])
        if (abs(err[0]) > .075 or abs(err[1]) > .075 or abs(np.arctan2(yaw[1, 0], yaw[0, 0])) > .16):
            self.reason = 'Stopped outside the approach corridor'
            return
        self.nom = q.copy()
        self.bank = (np.tile(self.d.qpos[self.qa], (45, 1)), np.zeros((45, 43)))   # hold current posture
        self.ramp = self.t
        self.stage = 'Unloaded destination dock: legs settle'

    def _visual(self, obs):
        def passes(h):
            return abs(h[1]) <= .18 and abs(self.edge_y - h[2] - self.goal[1]) <= ACQUIRE_LATERAL_M

        # Seed range first; while not yet acquired, sweep candidate ranges over the same depth frame when the seed
        # fails or is rejected by the gates. Sensor-only; no motion is commanded for this.
        hit = rack_front_gap(self.m, self.d, obs.depth, self.range, self.bias)
        if hit is None and not self.acquired:
            # Sweep only when the seed range gives no fit (round-5c order; the sweep-on-rejected variant lost
            # seeds 1 and 2 in round 5d).
            for cand in ACQUIRE_RANGES:
                hit = rack_front_gap(self.m, self.d, obs.depth, float(cand), self.bias)
                if hit is not None:
                    break
        rec = None
        if self.debug is not None:
            valid = int(np.count_nonzero((obs.depth > .15) & (obs.depth < 3.)))
            rec = dict(t=round(float(obs.frame_s), 3), range_in=round(float(self.range), 4),
                       bias_in=round(float(self.bias), 4), valid_depth_px=valid, hit=None, accepted=False)
            self.debug.append(rec)
            if len(self.debug) <= 3 and getattr(self, 'debug_dir', None):
                os.makedirs(self.debug_dir, exist_ok=True)
                np.savez(os.path.join(self.debug_dir, f'dest_frame_{len(self.debug)}.npz'), depth=obs.depth,
                         quat=self.d.qpos[3:7].copy(), joints=self.d.qpos[7:50].copy(), range_in=self.range)
        if hit is None:
            self.info['dest_fit'] = 'none'
            return
        distance, bias, edge, n, info = hit
        if rec is not None:
            rec['hit'] = dict(distance=round(distance, 4), heading=round(bias, 4), edge_pelvis=round(edge, 4),
                              y_est=round(self.edge_y - edge, 4), n_front=n, **info)
        self.info['dest_fit'] = dict(info, edge_pelvis=round(edge, 4), n_front=n)
        if not passes((distance, bias, edge)):
            return
        self.acquired = True
        if rec is not None:
            rec['accepted'] = True
        self.range, self.bias, self.y = distance, bias, self.edge_y - edge
        self.last_seen = obs.frame_s
        self.info.update(range_m=distance, lateral_m=float(self.y), heading_bias_rad=bias, frame_s=obs.frame_s)


class MissionSkill(LocoSkill):
    """LocoSkill with one added primitive: walk forward while holding an IMU heading (in the odometry frame)."""

    LOG = None      # diagnostic only (NAV_SETTLE_LOG): per-block settle criteria, set by Mission
    y_vis_last = None   # round 11: (visual y, time) of the last gap-edge fit during a target-range back-walk
    track = None        # round 12: {'r': tracked front range, 'p': odometry position at that fit}

    def track_init(self, r):
        """Start tracking the rack front at a range estimated from a good fit (dock or aisle)."""
        self.track = dict(r=float(r), p=self.p.copy())

    def predicted_range(self):
        """Tracked range carried forward by odometry (backward travel since the last accepted fit)."""
        if self.track is None:
            return None
        travel = -float((self.p - self.track['p']) @ self._fwd())
        return self.track['r'] + travel


    def _stop_check(self, gyro, rates):
        """Round 11 settle criterion for walks and step backs (turns keep their heading-only settle).

        The LocoSkill test needs gyro norm < SETTLE_GYRO and leg rates < SETTLE_RATE in every block for SETTLE_HOLD.
        SONIC stand sway after a walk puts one block over the threshold every few blocks, and each miss resets the
        hold (round 10e: the flags were true in about half of the settle blocks, never 25 in a row for seeds 2 and 4).
        Here the same two thresholds apply to the mean over the trailing 0.5 s (25 blocks); the hold then counts
        consecutive True flags as before.
        """
        gn = float(np.linalg.norm(gyro[-1]))
        rm = float(np.max(np.abs(rates[:12])))
        buf = self.prim.setdefault('settle_buf', [])
        buf.append((gn, rm))
        del buf[:-25]
        still = len(buf) == 25 and float(np.mean([b[0] for b in buf])) < SETTLE_GYRO \
            and float(np.mean([b[1] for b in buf])) < SETTLE_RATE
        if MissionSkill.LOG is not None:
            MissionSkill.LOG.append([round(self.t, 3), self.prim['kind'], round(gn, 4), round(rm, 4), bool(still)])
        return bool(still)

    def _visual(self, joints, depth):
        """Target-range back-walk (round 12): front range tracked in a narrow window around the odometry prediction."""
        p = self.prim
        if p is None or p['kind'] != 'vis_back' or 'target_range' not in p:
            return super()._visual(joints, depth)
        if depth is None:
            return
        self.vd.qpos[:] = 0.
        self.vd.qpos[2] = self.height
        self.vd.qpos[3:7] = self.quat
        self.vd.qpos[7:] = joints
        pred = self.predicted_range()
        if not p.get('acquired'):
            # Acquire: no reliable track below about 0.45 m, so sweep narrow windows over ACQ_RANGES while backing away.
            hit = None
            for cand in ACQ_RANGES_M:
                h = tracked_front(self.m, self.vd, depth, float(cand), self.last_bias)
                if h is not None and abs(h[1]) <= .06:
                    hit = h
                    break
            if hit is not None:
                p['acquired'] = True
        else:
            hit = None if pred is None else tracked_front(self.m, self.vd, depth, pred, self.last_bias)
        if self.mode == 'moving':
            self.moving_blocks += 1
        if hit is None:
            if not p.get('acquired'):
                return
            if p['last_hit'] is None:
                p['last_hit'] = self.t
            if self.mode == 'moving' and p['r0'] is not None and self.t - p['last_hit'] > VIS_LOST:
                self._finish(False, 'rack front lost')
            return
        distance, bias = float(hit[0]), float(hit[1])
        self.last_range, self.last_bias = distance, bias
        self.track_init(distance)
        if self.mode == 'moving':
            self.visible_blocks += 1
        if p['r0'] is None:
            p['r0'] = distance
        p['r'] = distance
        p['travel'] = distance - p['r0']
        p['last_hit'] = self.t
        hit_y = rack_front_gap(self.m, self.vd, depth, self.last_range, self.last_bias, hi=AISLE_HI, min_group_m=AISLE_MIN_GROUP_M)
        if hit_y is not None:
            y_new = float(p['src_edge'] - hit_y[2])       # world y of the robot (estimate frame, heading near 0)
            fresh = 'y_vis' in p and self.t - p['y_t'] < .3
            if not fresh or abs(y_new - p['y_vis']) <= .06:    # jump gate: reject a lateral fit more than 0.06 m from the last
                p['y_vis'] = y_new
                p['y_t'] = self.t
                self.y_vis_last = (y_new, self.t)

    def walk_to(self, x, y):
        """Round 12: body-frame walk with a heading hold on the heading at the call."""
        super().walk_to(x, y)
        self.prim['yaw_hold'] = float(self.yaw_u)

    def walk_hold(self, distance, heading, speed=None):
        """speed None keeps WALK_SPEED (the characterised default)."""
        self._begin('walk_hold', distance=float(distance), heading=float(heading),
                    speed=WALK_SPEED if speed is None else float(speed))

    def _twist(self):
        p = self.prim
        if p['kind'] == 'vis_back' and 'target_range' in p:
            # Round 11: stop when the tracked range reaches the target. Round 12: walks back while acquiring.
            if p['r'] is not None and p['r'] >= p['target_range'] - VIS_LEAD:
                return np.zeros(3)
            # Heading hold on the IMU heading at the start of the back-walk: an unheld back-walk drifted 0.2 rad (seed 1).
            err = wrap(p['yaw_hold'] - self.yaw_u)
            # Lateral servo on the visual gap edge to the aisle start y (DestApproach gains and clip).
            vy = 0.
            if p.get('lateral', True) and 'y_vis' in p and self.t - p['y_t'] < .3:
                vy = float(np.clip(1.35 * (START[1] - p['y_vis']), -.135, .135))
            return np.array([-BACK_SPEED, vy, np.clip(1.2 * err, -.3, .3)])
        if p['kind'] == 'walk_hold':
            travelled = float((self.p - p['p0']) @ self._fwd())
            if travelled >= p['distance'] - FORWARD_LEAD:
                return np.zeros(3)
            err = wrap(p['heading'] - self.yaw_u)
            return np.array([p['speed'], 0., np.clip(1.2 * err, -.3, .3)])
        if p['kind'] == 'walk_to':
            # Round 9: LocoSkill.walk_to commands WALK_SPEED (0.20 m/s), below the gait threshold for short moves.
            delta = p['goal'] - self.p
            dist = float(np.linalg.norm(delta))
            # Round 11: stop within 0.04 m. The 0.07 m stop (LocoSkill walk_to margin) left the start correction
            # 0.07 m short (round 11g seed 3: correction 0.106 m, moved 0.07 m). A 0.02 m stop never met the gait
            # sway (round 11h seed 3: move timeout). Speed stays at MISSION_WALK_SPEED (slower stalls the gait).
            if dist < .04:
                return np.zeros(3)
            R = sonic.rotation(self.quat)[:2, :2]
            body = R.T @ delta / dist
            # Round 12: heading hold on the heading at the call (a correction walk drifted 0.19 rad without it).
            return np.array([*(body * MISSION_WALK_SPEED), float(np.clip(1.2 * wrap(p['yaw_hold'] - self.yaw_u), -.3, .3))])
        return super()._twist()

    def _timeout(self):
        p = self.prim
        if p['kind'] == 'walk_hold':
            return MOVE_TIMEOUT + p['distance'] / .1
        if p['kind'] == 'walk_to':
            return MOVE_TIMEOUT + float(np.linalg.norm(p['goal'] - p['p0'])) / .1
        return super()._timeout()


class Mission:
    """Child-side state machine. Sees sensor packets only."""

    def __init__(self, root, weights):
        self.root = Path(root)
        self.weights = weights
        self.m = _model(self.root)
        self.qa, self.va, self.limits = _joint_set(self.m)
        self.cd = mj.MjData(self.m)            # joint-state mirror, used only for the torque law
        self.goal_s13 = observe_qpos(self.root, 'S13')
        self.goal_dest = observe_qpos(self.root, DEST_SLOT)
        self.vd = mj.MjData(self.m)
        self.src_edge = float(self.m.geom(SRC_POST).pos[1] + self.m.geom(SRC_POST).size[1])
        self.app = Approach(self.root, 'S13', weights)
        self.dest = None
        self.dest_t0 = 0.
        self.stage = 'approach_s13'
        self.skill = None
        self.plan = []
        self.act = None
        self.results = []
        self.events = []
        self.gyro_buf = []
        self.accel_buf = []
        self.ms = 0
        self.check = None
        self.debug = [] if os.environ.get('NAV_DEBUG_LOG') else None
        self.vis_to_active = False
        self.check_corrections = 0      # round 11: visual re-check after each start correction
        self.check_walks = 0            # round 12: walk corrections (at most CHECK_WALKS_MAX)
        self.check_turns = 0            # round 12: yaw corrections (at most CHECK_TURNS_MAX)
        MissionSkill.LOG = [] if os.environ.get('NAV_SETTLE_LOG') else None

    # ---- utilities -----------------------------------------------------
    def _torque(self, tq, joints, rates):
        """Position target to clipped torque (the same law the harness applies to plant joints)."""
        self.cd.qpos[7:] = joints
        self.cd.qvel[6:] = rates
        tau = self.skill.job.kp * (tq - self.cd.qpos[self.qa]) - self.skill.job.kd * self.cd.qvel[self.va]
        return np.clip(tau, self.limits[:, 0], self.limits[:, 1])

    def _event(self, name):
        self.events.append((round(self.ms * .001, 3), name))
        return name

    def _new_skill(self, quat, x_rack, y_rack, range_m, bias, joints):
        """Start a LocoSkill stage seeded from the last sensor-based rack-frame pose (no truth)."""
        skill = MissionSkill(self.root, self.weights)
        skill.quat = np.asarray(quat, float).copy()
        skill.heading = float(np.arctan2(sonic.rotation(skill.quat)[1, 0], sonic.rotation(skill.quat)[0, 0]))
        skill.yaw_u = skill.heading
        skill.p = np.array([x_rack, y_rack], float)
        skill.anchor = None
        skill.stance = None
        skill.last_range = float(range_m)
        skill.last_bias = float(bias)
        skill.last_joints = np.asarray(joints, float).copy()
        skill.hold_arms()                      # arms keep their current posture until the arm ramp
        self.gyro_buf, self.accel_buf = [], []  # the fit already includes samples up to handoff
        self.skill = skill
        return skill

    # ---- stage transitions ----------------------------------------------
    def _leg1_done(self, joints):
        y_rack = float(self.app.y)
        self._new_skill(self.app.imu, -float(self.app.range), y_rack, self.app.range, 0., joints)
        self.plan = [('stand', STAND_S), ('arms', ), ('vis_back', STEP_BACK_LEG1_M), ('turn', -HALF_PI),
                     ('walk_to_y', self.goal_dest[1], -HALF_PI), ('turn', HALF_PI)]
        self.stage = 'leg2_skill'
        return self._event('S13 dock ready')

    def _start_dest(self):
        self.dest = DestApproach(self.root, DEST_SLOT, self.weights,
                                 range0=-float(self.skill.p[0]), y0=float(self.skill.p[1]))
        self.dest.debug = self.debug
        self.dest.debug_dir = os.environ.get('NAV_DEBUG_LOG')
        self.dest.d.qpos[3:7] = self.skill.quat
        self.dest_t0 = self.ms * .001
        self.stage = 'dest_approach'
        return self._event('Destination approach started')

    def _dest_done(self, joints):
        y_rack = float(self.dest.y)
        self._new_skill(self.dest.imu, -float(self.dest.range), y_rack, self.dest.range, 0., joints)
        # Round 10b: no stand and no arm ramp at the dock (the contact starts there). Step back with the arms
        # unchanged, then the mirror return: +y to the aisle y, -x to the start x (forward walks only), yaw 0.
        self.plan = [('stand', STAND_S), ('vis_step', STEP_VIS_RANGE_M), ('turn', HALF_PI),
                     ('walk_to_y', START[1], HALF_PI, 0.), ('turn', -HALF_PI), ('aisle_fit', ),
                     ('vis_to', -float(START[0])), ('check', )]
        self.stage = 'leg3_skill'
        return self._event('Destination dock ready')

    # ---- per-millisecond step -------------------------------------------
    def step(self, t, joints, rates, gyro, accel, depth, frame_s):
        self.ms = int(round(t * 1000))
        self.gyro_buf = (self.gyro_buf + [np.asarray(gyro, float)])[-20:]
        self.accel_buf = (self.accel_buf + [np.asarray(accel, float)])[-20:]
        status = dict(stage=self.stage, event=None, fail=False, done=False, reason='')
        if self.stage == 'approach_s13':
            tau, _, _, reason, info = self.app.tick(Sample(t, joints.copy(), rates.copy(), gyro.copy(),
                                                          accel.copy(), None, depth, frame_s))
            if self.app.ready:
                status['event'] = self._leg1_done(joints)
            elif reason:
                status.update(fail=True, reason='S13 approach: ' + str(reason))
                status['event'] = self._event('failed S13 approach')
                self.stage = 'failed'
            return tau, status
        if self.stage == 'dest_approach':
            tl = t - self.dest_t0
            fs = tl if depth is not None else None
            tau, _, _, reason, info = self.dest.tick(Sample(tl, joints.copy(), rates.copy(), gyro.copy(),
                                                          accel.copy(), None, depth, fs))
            if self.dest.ready:
                status['event'] = self._dest_done(joints)
            elif reason:
                status.update(fail=True, reason='Destination approach: ' + str(reason))
                status['event'] = self._event('failed destination approach')
                self.stage = 'failed'
            return tau, status
        if self.stage in ('leg2_skill', 'leg3_skill'):
            return self._skill_step(t, joints, rates, depth, status)
        status.update(done=self.stage == 'done', fail=self.stage == 'failed')
        return np.zeros(43), status

    def _skill_step(self, t, joints, rates, depth, status):
        skill = self.skill
        if self.check is not None and depth is not None:
            view = self._pelvis_view(joints)
            if self.check.get('mode') == 'aisle':
                # Aisle: range and plane heading from rack_front (yaw correction); the gap edge only when it exists.
                pred = skill.predicted_range()
                raw = None
                if pred is not None:
                    tr = tracked_front(self.m, view, depth, pred, skill.last_bias)
                    raw = None if tr is None else (tr[0], tr[1])
                if raw is None:
                    raw = rack_front(self.m, view, depth, skill.last_range, skill.last_bias)
                if raw is None:
                    for cand in ACQUIRE_RANGES:
                        raw = rack_front(self.m, view, depth, float(cand), skill.last_bias)
                        if raw is not None:
                            break
                if raw is None:
                    self.check['fits'].append(None)
                else:
                    skill.last_range = float(raw[0])
                    skill.track_init(float(raw[0]))
                    gap = rack_front_gap(self.m, view, depth, float(raw[0]), float(raw[1]), hi=AISLE_HI, min_group_m=AISLE_MIN_GROUP_M)
                    self.check['fits'].append((float(raw[0]), float(raw[1]), None if gap is None else float(gap[2])))
            else:
                hit = rack_front_gap(self.m, view, depth, skill.last_range, skill.last_bias)
                if hit is None:
                    # Round 11: acquisition sweep over candidate ranges when the odometry seed misses (sensor-only, as DestApproach).
                    for cand in ACQUIRE_RANGES:
                        hit = rack_front_gap(self.m, view, depth, float(cand), skill.last_bias)
                        if hit is not None:
                            break
                if hit is not None:
                    skill.last_range = float(hit[0])
                self.check['fits'].append(None if hit is None else (hit[0], hit[1], hit[2]))
        if self.ms % 20 == 0 and self.ms > 0:
            *_, fallen = skill.block(joints, rates, np.asarray(self.gyro_buf, float),
                                     np.asarray(self.accel_buf, float), round(t, 6), depth=depth)
            if fallen:
                self.stage = 'failed'
                status.update(fail=True, reason='fall (sensor tilt)')
                status['event'] = self._event('failed fall')
                return np.zeros(43), status
            self._advance(status, joints)
            if self.stage in ('failed', 'done'):
                status.update(done=self.stage == 'done', fail=self.stage == 'failed')
                if status['event'] is None:
                    status['event'] = self.events[-1][1]
                return np.zeros(43), status
        return self._torque(skill.job.targetq.copy(), joints, rates), status

    def _pelvis_view(self, joints):
        """Pelvis-frame kinematics for rack_front (the frame LocoSkill uses for its own rack fit)."""
        skill = self.skill
        self.vd.qpos[:] = 0.
        self.vd.qpos[2] = skill.height
        self.vd.qpos[3:7] = skill.quat
        self.vd.qpos[7:] = joints
        return self.vd

    def _advance(self, status, joints):
        """Runs at each 20 ms control block: completes or starts plan actions."""
        skill = self.skill
        if self.act is not None:
            kind = self.act[0]
            if kind == 'stand':
                if self.ms * .001 - self.act[1] >= STAND_S:
                    self.act = None
            elif kind == 'arms':
                q0, t0 = self.act[1], self.act[2]
                frac = float(np.clip((self.ms * .001 - t0) / ARM_RAMP_S, 0., 1.))
                skill.job.targetq[skill.arm_idx] = q0[skill.arm_idx] * (1. - frac)
                if frac >= 1.:
                    self.act = None
            elif kind == 'check':
                if self.ms * .001 - self.act[1] >= CHECK_S:
                    self._finish_check(status)
                    return
            elif skill.mode in ('done', 'failed'):
                res = skill.result
                self.results.append(dict(kind=res['kind'], ok=res['ok'], reason=res['reason'],
                                         yaw_rad=res['yaw_rad'], forward_m=res['forward_m'],
                                         duration_s=res['duration_s'], t_end=round(self.ms * .001, 3)))
                turn_angle = self.act[1] if (self.act is not None and len(self.act) > 1) else None
                self.act = None
                if (not res['ok'] and res['kind'] == 'turn' and res['reason'] == 'settle timeout'
                        and turn_angle is not None):
                    residual = float(turn_angle - res['yaw_rad'])     # IMU-measured, sensor-only
                    if abs(residual) < TURN_ACCEPT_RAD:
                        self.results[-1].update(ok=True, reason='settle timeout accepted', residual_rad=residual)
                        res = dict(res, ok=True)
                    else:
                        self.results[-1].update(residual_rad=residual)
                if not res['ok']:
                    self.stage = 'failed'
                    status.update(fail=True, reason=f"{res['kind']}: {res['reason']}")
                    status['event'] = self._event('failed ' + res['kind'])
                    return
                if res['kind'] == 'vis_back':
                    skill.p[0] = -float(skill.last_range)    # re-anchor x on the rack-front range
                    if self.vis_to_active and skill.y_vis_last is not None \
                            and self.ms * .001 - skill.y_vis_last[1] < .3:
                        skill.p[1] = float(skill.y_vis_last[0])      # round 11: re-anchor y on the visual gap edge
                    self.vis_to_active = False
                    skill.anchor = None
        if self.act is not None:
            return
        if not self.plan:
            if self.stage == 'leg2_skill':
                status['event'] = self._start_dest()
                return
            self.stage = 'done'
            status['event'] = self._event('mission done')
            return
        item = self.plan.pop(0)
        kind = item[0]
        if kind == 'stand':
            self.act = ('stand', self.ms * .001)
        elif kind == 'arms':
            self.act = ('arms', np.asarray(joints, float).copy(), self.ms * .001)
        elif kind == 'vis_back':
            skill.step_back_visual(item[1], skill.last_range)
            self.act = ('vis_back',)
        elif kind == 'step_back_odo':
            # Round 10b: odometry step back, for the dock posture where the head sees no rack front at 0.35 m.
            skill.step_back(item[1])
            self.act = ('step_back',)
        elif kind == 'turn':
            skill.turn_in_place(item[1])
            self.act = ('turn', float(item[1]))
        elif kind == 'walk_hold':
            skill.walk_hold(item[1], item[2])
            self.act = ('walk_hold',)
        elif kind == 'aisle_fit':
            # Round 11: visual re-anchor of odometry y on the source rack front before the back-walk (sensor-only).
            skill.last_range = float(max(.5, -skill.p[0]))     # gate seed from odometry x (the dock range is stale)
            self.check = dict(fits=[], mode='aisle')
            self.act = ('check', self.ms * .001)
        elif kind == 'vis_step':
            # Round 12: visual step back from the dock to the target range, tracked in a narrow window from the dock range.
            seed = float(max(.25, skill.last_range))
            skill.step_back_visual(max(.3, float(item[1]) - seed) + .5, seed)
            skill.prim['target_range'] = float(item[1])
            skill.prim['yaw_hold'] = float(skill.yaw_u)
            skill.prim['src_edge'] = self.src_edge
            skill.prim['lateral'] = False
            skill.track_init(seed)
            skill.prim['acquired'] = False
            self.act = ('vis_back',)
        elif kind == 'vis_to':
            # Round 11: back-walk on the head-depth rack-front range until the target range (no 180 degree turn).
            seed = float(max(.5, -skill.p[0]))           # range seed from odometry (the dock range is stale here)
            skill.track_init(seed)
            skill.step_back_visual(max(.3, float(item[1]) - seed) + .5, seed)
            skill.prim['target_range'] = float(item[1])
            skill.prim['acquired'] = False
            skill.prim['yaw_hold'] = float(skill.yaw_u)
            skill.prim['src_edge'] = self.src_edge
            self.vis_to_active = True
            self.act = ('vis_back',)
        elif kind == 'check':
            # Round 10b: seed the start-check range gate from odometry (the robot's own estimate), not the dock range.
            skill.last_range = float(max(.5, -skill.p[0]))
            self.check = dict(fits=[])
            self.act = ('check', self.ms * .001)
        elif kind == 'walk_to_xy':
            # Forward distance along the heading from the odometry position to the target x (x-walks only).
            fwd = np.array([np.cos(float(item[2])), np.sin(float(item[2]))])
            target = np.array([float(item[1]), float(skill.p[1])])   # x-walk: the y component is the current y
            dist = float((target - skill.p) @ fwd) - float(item[3])
            if dist < -.10:
                self.stage = 'failed'
                status.update(fail=True, reason='walk_to_xy overshoot')
                status['event'] = self._event('failed walk_to_xy overshoot')
                return
            if dist <= .05:
                self.act = None
                return self._advance(status, joints)
            skill.walk_hold(dist, item[2], speed=MISSION_WALK_SPEED)
            self.act = ('walk_hold',)
        elif kind == 'walk_to_y':
            # Distance from the current odometry y to the target y, at the moment the walk starts.
            direction = -1. if item[2] < 0 else 1.
            # Leg odometry drifted 0.19 m past the target in one walk (round 5 diagnostic): stop EARLY_STOP_M short,
            # so the destination rack stays inside the lateral window where both fronts are visible.
            remaining = direction * (float(item[1]) - float(skill.p[1]))   # odometry distance to the target
            if remaining < -.10:
                self.stage = 'failed'
                status.update(fail=True, reason='walk_to_y overshoot')
                status['event'] = self._event('failed walk_to_y overshoot')
                return
            margin = float(item[3]) if len(item) > 3 else EARLY_STOP_M   # return walk: no early stop
            dist = remaining - margin
            if dist <= .05:
                self.act = None
                return self._advance(status, joints)
            skill.walk_hold(dist, item[2], speed=MISSION_WALK_SPEED)
            self.act = ('walk_hold',)
        elif kind == 'turn_fix_abs':
            angle = float(wrap(item[1] - skill.yaw_u))   # measured at the moment the turn starts
            if abs(angle) < .02:
                self.act = None
                return self._advance(status, joints)
            if abs(angle) < TURN_CMD_MIN:
                # Round 12: a turn below the dead band (YAW_TOL) does not move; command at least TURN_CMD_MIN in its direction.
                angle = float(np.sign(angle) * TURN_CMD_MIN)
            skill.turn_in_place(angle)
            self.act = ('turn', angle)

    def _finish_check(self, status):
        """Aisle start check: fit the source rack and correct the pose with two short primitives."""
        mode = self.check.get('mode')
        fits = [f for f in self.check['fits'] if f is not None]
        self.check = None
        if mode == 'aisle':
            if len(fits) < 3:
                self.stage = 'failed'
                status.update(fail=True, reason='aisle fit: rack not visible')
                status['event'] = self._event('failed aisle fit')
                return
            bias = float(np.median([f[1] for f in fits]))
            yaw_abs = float(wrap(self.skill.heading + bias))     # absolute yaw of the robot (rack front is at yaw 0)
            edges = [f[2] for f in fits if f[2] is not None]
            rec = dict(kind='aisle_fit', ok=True, odo_y_before=float(self.skill.p[1]), yaw_visual=yaw_abs, n=len(fits),
                       n_edge=len(edges))
            ranges = [f[0] for f in fits]
            x_vis = -float(np.median(ranges))
            y_vis = self.src_edge - float(np.median(edges)) if len(edges) >= 3 else None
            # Plausibility gate (round 11 review): re-anchor only when the visual fit moves odometry by less than 0.30 m.
            ok_x = abs(x_vis - self.skill.p[0]) < .30
            ok_y = y_vis is not None and abs(y_vis - self.skill.p[1]) < .30
            if ok_x:
                self.skill.p[0] = x_vis                           # round 11: x from the aisle rack-front range
            if ok_y:
                rec.update(reason='odometry y re-anchored', y_visual=y_vis)
                self.skill.p[1] = y_vis
            else:
                rec.update(reason='y not re-anchored (no gap edge or fit beyond 0.30 m of odometry)')
            self.skill.anchor = None                               # else the stance anchor restores the old odometry
            rec.update(x_visual=float(self.skill.p[0]))
            self.results.append(rec)
            self.act = None
            if abs(yaw_abs) > YAW_TOL:
                self.plan.insert(0, ('turn_fix_abs', float(self.skill.yaw_u - yaw_abs)))
            return
        if len(fits) < 3:
            self.stage = 'failed'
            status.update(fail=True, reason='start check: rack not visible')
            status['event'] = self._event('failed start check')
            return
        rng_m = float(np.median([f[0] for f in fits]))
        bias = float(np.median([f[1] for f in fits]))
        y_est = self.src_edge - float(np.median([f[2] for f in fits]))
        x_est = -rng_m
        # Round 10b: reject a fit that disagrees with odometry by more than 0.3 m (seed 4 round 9 was 1 m off).
        odo_x, odo_y = float(self.skill.p[0]), float(self.skill.p[1])
        if abs(x_est - odo_x) > .30 or abs(y_est - odo_y) > .30:
            self.check_estimate = dict(x=x_est, y=y_est, odo_x=odo_x, odo_y=odo_y, rejected=True, n=len(fits))
            self.stage = 'failed'
            status.update(fail=True, reason='start check rejected: fit disagrees with odometry')
            status['event'] = self._event('failed start check (inconsistent)')
            return
        dx, dy = START[0] - x_est, START[1] - y_est
        self.check_estimate = dict(x=x_est, y=y_est, bias=bias, n=len(fits))
        psi = float(wrap(self.skill.heading))
        yaw_at_check = float(self.skill.yaw_u)
        yaw_abs = float(wrap(psi + bias))          # absolute yaw of the robot (the start yaw is 0)
        xy_bad = abs(dx) > CHECK_X_M or abs(dy) > CHECK_Y_M
        yaw_bad = abs(yaw_abs) > CHECK_YAW_M
        if not xy_bad and not yaw_bad:
            # Round 9: already inside the start tolerance; a short correction would stall below the gait threshold.
            self.results.append(dict(kind='start_check', ok=True, reason='within tolerance, correction skipped',
                                     x_est=x_est, y_est=y_est, correction=[float(dx), float(dy)], bias=bias, yaw_abs=yaw_abs,
                                     n=len(fits)))
            self.act = None
            return
        if (xy_bad and self.check_walks >= CHECK_WALKS_MAX) or (yaw_bad and self.check_turns >= CHECK_TURNS_MAX):
            self.stage = 'failed'
            status.update(fail=True, reason='start check: correction limit reached')
            status['event'] = self._event('failed start check (limit)')
            return
        self.plan = []
        self.check_corrections += 1
        if xy_bad:
            self.check_walks += 1
            c, sn = np.cos(-(psi + bias)), np.sin(-(psi + bias))   # rack-frame offset -> body frame
            # Round 12: corrections below 0.10 m are commanded in full (a 0.6 gain on 0.075 m fell under the walk's own stop).
            g = 1. if np.hypot(dx, dy) < .10 else CORRECT_GAIN
            self.skill.walk_to(g * (c * dx - sn * dy), g * (sn * dx + c * dy))
            self.act = ('walk_to',)
        else:
            self.act = None
        if yaw_bad:
            self.check_turns += 1
            self.plan.append(('turn_fix_abs', yaw_at_check - (psi + bias)))
        self.plan.append(('check', ))               # visual re-check after each correction (closed loop, bounded budgets)
        self.results.append(dict(kind='start_check', ok=True, reason='visual', x_est=x_est, y_est=y_est,
                                 correction=[float(dx), float(dy)], bias=bias, yaw_abs=yaw_abs, n=len(fits)))

    def summary(self):
        return dict(results=self.results, events=self.events, stage=self.stage, check=getattr(self, 'check_estimate', None),
                    dest_debug=self.debug, settle_log=MissionSkill.LOG)


def _worker(pipe, root, weights):
    mission = Mission(root, weights)
    pipe.send('ready')
    while True:
        packet = pipe.recv()
        if packet is None:
            break
        t, joints, rates, gyro, accel, depth, frame_s = packet
        tau, status = mission.step(t, joints, rates, gyro, accel, depth, frame_s)
        pipe.send((tau, status))
    pipe.send(mission.summary())
    pipe.close()


def _rack_contacts(m, d, pairs=None):
    """Robot-to-rack contacts in the plant (evaluator only). Robot is the pelvis tree; racks and fixtures are source*/target* bodies.

    If pairs is a list, it receives (robot body, rack geom, rack body) for each contact.
    """
    pelvis = m.body('pelvis').id
    rack = []
    for a, b in d.contact.geom:
        ba, bb = m.geom_bodyid[[a, b]]
        ra, rb = m.body_rootid[ba], m.body_rootid[bb]
        if (ra == pelvis) == (rb == pelvis):
            continue
        robot_g, other_g = (a, b) if ra == pelvis else (b, a)
        other = bb if ra == pelvis else ba
        name = m.body(other).name
        if name.startswith(('source', 'target')):
            rack.append(name)
            if pairs is not None:
                pairs.append((m.body(m.geom_bodyid[robot_g]).name, m.geom(other_g).name, name))
    return rack


def _pose_error(d, goal_xy, goal_yaw):
    base = d.qpos[:2]
    yaw = float(np.arctan2(sonic.rotation(d.qpos[3:7])[1, 0], sonic.rotation(d.qpos[3:7])[0, 0]))
    return dict(x=float(base[0] - goal_xy[0]), y=float(base[1] - goal_xy[1]),
                yaw=float(wrap(yaw - goal_yaw)))


def run(out, seed, root=None, weights=None, max_s=150.):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    root = Path(os.environ['TRIM_ROOT'] if root is None else root)
    weights = os.environ['TRIM_MODELS'] if weights is None else weights
    m = mj.MjModel.from_xml_path(str(root / 'g1_free.xml'))
    d = mj.MjData(m)
    assert np.isclose(m.opt.timestep, .001) and m.nu == 43
    d.qpos[:50] = start_qpos(root)
    rng = np.random.default_rng(seed)
    if seed:      # the engine's seed-perturbed walk start
        d.qpos[:2] += rng.uniform([-.075, -.03], [.075, .03])
        angle = rng.uniform(-.055, .055)
        d.qpos[3:7] = [np.cos(angle / 2), 0., 0., np.sin(angle / 2)]
    mj.mj_forward(m, d)
    goal_s13 = observe_qpos(root, 'S13')
    goal_dest = observe_qpos(root, DEST_SLOT)
    start_truth = dict(x=float(d.qpos[0]), y=float(d.qpos[1]))
    ctx = mp.get_context('spawn')
    parent, child = ctx.Pipe()
    proc = ctx.Process(target=_worker, args=(child, str(root), weights))
    proc.start()
    child.close()
    assert parent.recv() == 'ready'
    marks = {}          # event name -> truth snapshot
    legs = {1: dict(t0=0., leg_fall=0, rack_ms=0, invalid_ms=0, pairs=set()),
            2: dict(t0=None, leg_fall=0, rack_ms=0, invalid_ms=0, pairs=set()),
            3: dict(t0=None, leg_fall=0, rack_ms=0, invalid_ms=0, pairs=set())}
    leg_now = 1
    trace = []
    # Diagnostic only (NAV_DEBUG_LOG): truth is logged by the parent for analysis and never sent to the controller.
    debug_truth = [] if os.environ.get('NAV_DEBUG_LOG') else None
    contact_log = []   # evaluator only: time, stage, leg and the robot body / rack geom pairs of each contact step
    falls = 0
    prev_fell = False
    first_fall = None
    rack_pairs = set()
    stage_t = {}
    reason = ''
    final = None
    wall0 = perf_counter()
    cam_renderer = mj.Renderer(m, height=270, width=480, max_geom=8000)
    try:
        for i in range(int(round(max_s / .001))):
            t = i * .001
            depth = None
            frame = None
            if i % 100 == 0:
                mj.mj_forward(m, d)
                cam_renderer.update_scene(d, camera='g1_head_rgb')
                cam_renderer.enable_depth_rendering()
                depth = cam_renderer.render().copy()
                cam_renderer.disable_depth_rendering()
                if seed:
                    depth = depth + rng.normal(0, .0006, depth.shape)
                    depth[rng.random(depth.shape) < .05] = 0.
                depth = depth.astype(np.float32)
                frame = t
            joints = d.qpos[7:50].copy()
            rates = d.qvel[6:49].copy()
            gyro = d.sensor('imu-pelvis-angular-velocity').data.copy()
            accel = d.sensor('imu-pelvis-linear-acceleration').data.copy()
            parent.send((t, joints, rates, gyro, accel, depth, frame))
            resp = parent.recv()
            tau, status = resp
            if status['stage'] in ('leg2_skill', 'dest_approach') and leg_now == 1:
                leg_now = 2
            if status['stage'] == 'leg3_skill' and leg_now == 2:
                leg_now = 3
            # Evaluator checks on the plant state at this physics step.
            ground, invalid = _score(m, d)
            pairs_now = []
            rack = _rack_contacts(m, d, pairs_now)
            if rack:
                contact_log.append([round(t, 3), status['stage'], leg_now, pairs_now[:3]])
            legs[leg_now]['rack_ms'] += int(bool(rack))
            legs[leg_now]['invalid_ms'] += int(invalid)
            legs[leg_now]['pairs'].update(rack)
            rack_pairs.update(rack)
            tilt = np.degrees(np.arccos(np.clip(sonic.rotation(d.qpos[3:7])[2, 2], -1, 1)))
            fell = bool(d.qpos[2] < .55 or tilt > 25)
            if fell and not prev_fell:
                falls += 1
                legs[leg_now]['leg_fall'] += 1
                if first_fall is None:
                    first_fall = t
            prev_fell = fell
            if i % 10 == 0:
                trace.append([round(t, 3), d.qpos[:3].round(4).tolist(), d.qpos[3:7].round(5).tolist(),
                              status['stage'], int(bool(rack))])
            if debug_truth is not None and i % 100 == 0:
                debug_truth.append([round(t, 3), round(float(d.qpos[0]), 4), round(float(d.qpos[1]), 4), round(float(d.qpos[2]), 4),
                                    round(float(np.arctan2(sonic.rotation(d.qpos[3:7])[1, 0],
                                                           sonic.rotation(d.qpos[3:7])[0, 0])), 4), status['stage']])
            if status['event']:
                snap = dict(t=round(t, 3), stage=status['stage'],
                            base=d.qpos[:3].round(4).tolist(), yaw_rad=float(np.arctan2(
                                sonic.rotation(d.qpos[3:7])[1, 0], sonic.rotation(d.qpos[3:7])[0, 0])))
                marks.setdefault(status['event'], snap)
                stage_t[status['event']] = t
            d.ctrl[:] = tau
            mj.mj_step(m, d)
            if status['done'] or status['fail']:
                final = dict(t=round(t, 3), stage=status['stage'], fail=status['fail'], done=status['done'],
                             reason=status.get('reason', ''))
                break
        else:
            reason = 'time limit'
    finally:
        cam_renderer.close()
    parent.send(None)
    summary = parent.recv()
    parent.close()
    proc.join(timeout=10)
    if proc.is_alive():
        proc.terminate()
        raise RuntimeError('mission controller did not exit')
    if proc.exitcode not in (0, None):
        raise RuntimeError('mission controller failure')
    wall = perf_counter() - wall0
    t_s13 = stage_t.get('S13 dock ready')
    t_dest = stage_t.get('Destination dock ready')
    t_done = stage_t.get('mission done')
    fail_name = [k for k in stage_t if str(k).startswith('failed')]
    ev_names = list(stage_t)

    def leg(name, t_start, t_end, goal_xy, goal_yaw, verdict_ok, falls_n, rack_ms, inv_ms, pairs):
        if t_end is None:
            return dict(success=False, ended=False, time_s=None, dock_error=None, falls=falls_n,
                        rack_contact_ms=rack_ms, invalid_contact_ms=inv_ms, rack_contact_bodies=sorted(pairs),
                        failure=final and final.get('reason') or reason or 'not reached')
        snap = marks[name]
        err = dict(x=round(snap['base'][0] - goal_xy[0], 4), y=round(snap['base'][1] - goal_xy[1], 4),
                   yaw=round(float(wrap(snap['yaw_rad'] - goal_yaw)), 4))
        ok = bool(verdict_ok and abs(err['x']) <= TOL_XY and abs(err['y']) <= TOL_XY and abs(err['yaw']) <= TOL_YAW
                  and falls_n == 0 and rack_ms == 0 and inv_ms == 0)
        return dict(success=ok, ended=True, time_s=round(t_end - t_start, 3), dock_error=err,
                    falls=falls_n, rack_contact_ms=rack_ms, invalid_contact_ms=inv_ms,
                    rack_contact_bodies=sorted(pairs), verdict_ok=bool(verdict_ok))

    l1 = legs[1]
    l2 = legs[2]
    l3 = legs[3]
    leg1 = leg('S13 dock ready', 0., t_s13, goal_s13[:2], 0., t_s13 is not None,
               l1['leg_fall'], l1['rack_ms'], l1['invalid_ms'], l1['pairs'])
    leg2 = leg('Destination dock ready', t_s13, t_dest, goal_dest[:2], 0., t_dest is not None,
               l2['leg_fall'], l2['rack_ms'], l2['invalid_ms'], l2['pairs'])
    leg3 = leg('mission done', t_dest, t_done, START[:2], 0., t_done is not None,
               l3['leg_fall'], l3['rack_ms'], l3['invalid_ms'], l3['pairs'])
    result = dict(seed=seed, legs=dict(s13_dock=leg1, dest_dock=leg2, return_to_start=leg3),
                  full_loop_s=t_done, mission_end=final, controller_reason=final and final.get('reason') or reason,
                  events=[[t, n] for t, n in summary['events']], stage_marks=stage_t,
                  controller_results=summary['results'], check_estimate=summary.get('check'),
                  falls_total=falls, first_fall_s=first_fall, rack_contact_bodies=sorted(rack_pairs),
                  sim_s=round(i * .001 + .001, 3), wall_s=round(wall, 2), rtf=round((i + 1) * .001 / wall, 3),
                  start_truth=start_truth, seed_perturbed=bool(seed),
                  trace_sha256=None, code_sha256=sonic.file_sha256(Path(__file__)),
                  fail_marks=fail_name, s13_goal=goal_s13[:3].tolist(), dest_goal=goal_dest[:3].tolist(),
                  dest_debug=summary.get('dest_debug'), debug_truth=debug_truth, settle_log=summary.get('settle_log'),
                  contact_log=contact_log[:600], contact_steps=len(contact_log))
    (out / 'trace.json').write_text(json.dumps(trace) + '\n')
    result['trace_sha256'] = sonic.file_sha256(out / 'trace.json')
    (out / 'result.json').write_text(json.dumps(result, indent=2, allow_nan=False, default=str) + '\n')
    print(json.dumps({k: result[k] for k in ('seed', 'legs', 'full_loop_s', 'controller_reason', 'wall_s')},
                     default=str), flush=True)
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--max-s', type=float, default=150.)
    a = ap.parse_args()
    run(a.out, a.seed, max_s=a.max_s)
