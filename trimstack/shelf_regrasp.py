"""Shelf-supported regrasp sequence for long insert-slot trims (dev flag shelf_regrasp, default off). Simulation only.

The policy-side state machine runs inside the sensor-only policy process:
  stroke 1   library end grasp, shelf-supported pull STROKES[0] (existing Pick with insert_pull)
  release    lower by the insert lift, open to the grasp's open posture, retract along -x, stow the arm
  step back  SONIC stand, arms down, head-depth visual step back STEP_BACK_M (locomotion.LocoSkill)
  stance     re-enter a static stance: base x from the rack-front range, heading from the gyro and the plane bias,
             y from leg odometry, torso and arm to the dock observation posture
  observe    new head RGB-D frame, pulled-part fit (vision_pulled) seeded from the release pose
  stroke 2   library end grasp, pull STROKES[1]
  release    as above, then observe again (no base move)
  regrasp    near-CoM bank (ranked by the planner at the estimate), withdraw FINAL_PULL_M (long-pull branch)
Inputs are the same as the docked controller (encoders, rates, pelvis IMU, head RGB-D on request) plus the
public near-CoM candidate bank. No plant pose, contact or evaluator data is read. Truth is evaluator-only.
"""
import hashlib
import json
import os
import sys
from time import perf_counter
from pathlib import Path

import numpy as np
import mujoco as mj

from .grasps import rank
from .motion import Pick, Unreachable, dock_qpos, observe_qpos, _layout, _sample_surface, _sample_box, _sample_sphere, \
    support_margin
from .policy import Controller, settings_for, cad_path
from .vision import make_spec, intrinsics
from .vision_pulled import estimate_pulled, fit_front_end, end_in_view
from .rack_lateral import rack_walls, fit_walls, LAT_AGREE_M

LOOKS_MAX = 2   # dev flag lateral_walls: re-looks at the pulled part after a refusal, then stop (NOTES 54)

STROKES = (0.20, 0.30)          # S07 sequence from the planner-only stance search (NOTES §11)
STEP_BACK_M = 0.20
FINAL_PULL_M = 0.365
RETRACT_M = 0.10
RAISE_M = (0.015, 0.02, 0.025, 0.03, 0.04)   # tried in order
RETRACT_CLEAR_M = 0.002         # release 2: the open hand may not come closer to the part (prior pose) than min(this,
                                # its distance when open); else the retract backs off first (NOTES 24)
RETRACT_FIRST_BACK_M = 0.02     # back-first retract: straight back this far before the raise
# Dev flag release2_relax (NOTES 40), default off: when every release-2 retract is refused, the back-first retracts
# again with these alternatives in this order, ramped in over the straight-back part: hand re-orientation (rad)
# about the hand y then x axis, then a world lateral offset (m). Same IK, continuity, bank and hand-part checks.
RELAX_ALTERNATIVES = (('rot', 1, .15), ('rot', 1, -.15), ('rot', 0, .15), ('rot', 0, -.15), ('lat', None, -.01))
STAND_S = 1.0
RANGE_FRAMES = 8      # head depth frames (100 ms apart) for the post-step-back range fit
RANGE_HITS = 3        # fits needed; the median range and plane heading are used
RANGE_TOL_M = .03     # stance shortfall accepted without another step back
MAX_STEPS = 3         # step-back moves in all
Y_GATE_M = .10       # an edge-based lateral position this far from odometry is not used
RANGE_GATE_M = .20    # a fit this far from the odometry seed is rejected (leg odometry under-reads backward steps)
ARM_RAMP_S = 1.0
STANCE_S = 2.5
PART_CLEAR_M = .01    # robot (not the right hand) to estimated part surface, along the whole planned path
PART_TRIES = 6        # planner calls per plan (each drops the candidate that failed the part clearance)
def _over_plan_budget(obj):
    """Planning budget state of this tick (set in _plan_next). 'calls': the deterministic limit (Pick calls per tick,
    MAX_PLAN_CALLS). 'time': the wall-clock safety stop (PLAN_TIME_STOP_S), never expected to decide. None: within."""
    if getattr(obj, '_plan_calls', 0) > MAX_PLAN_CALLS:
        return 'calls'
    if perf_counter() > getattr(obj, '_plan_deadline', float('inf')):
        return 'time'
    return None


def _count_pick(obj):
    """Count one planner (Pick) call of this tick; returns the budget state after it."""
    obj._plan_calls = getattr(obj, '_plan_calls', 0) + 1
    return _over_plan_budget(obj)


MAX_PLAN_CALLS = 60   # deterministic planning budget: Pick calls per tick (all variants, retries, entries, re-centres).
                      # Not yet calibrated on development seeds (NOTES 55.17c): a refusal at this count is a failure.
PLAN_TIME_STOP_S = 45.0  # wall-clock safety stop only (below the 70 s sensor poll limit); it refuses and is recorded
# (held-out S09 721 kept the policy in one plan for more than 70 s; the sensor poll limit is 70 s). A single Pick call is not interruptible.
STANCE_SETTLE_S = 1.0
# Body-clearing regrasp (planner-only probe, NOTES §14): when the default regrasp plan fails the part clearance,
# re-plan with the waist turned so the right shoulder moves away from the part and with the part moved sideways in
# the slot (away from the pelvis) early in the withdraw; the variant with the largest clearance is used.
BODY_CLEAR_YAW = (0.3, 0.4)     # waist yaw magnitudes (rad) tried
BODY_CLEAR_EXIT_YAW = 0.2       # further waist yaw during the withdraw (rad)
BODY_CLEAR_LAT_MAX = 0.03       # sideways move cap (m)
BODY_CLEAR_LAT_FRAC = 0.15      # completed over this fraction of the withdraw
SLOT_SIDE_MARGIN_M = 0.005      # kept to the slot's side bound (scene layout) at the estimate
GRIP_MONITOR = 'thumb_slack'    # regrasp hold monitor (NOTES section 15): fingers and thumb both slack
HAND_CLEAR_M = 0.005            # right hand / wrist to the estimated part before the guarded approach
PRE_GRASP = ('settle', 'orient torso', 'align', 'entry')   # plan phases checked by hand_margin
PREGRASP_GRAZE_M = 0.002        # the pre-grasp hand (start of the guarded approach) may be at most this far inside
START_TOL_RAD = 1e-3            # hand_margin skips waypoints within this of the measured start posture (all joints)
ENTRY_FINAL = 3                 # last entry (or align, without entry) waypoints: the final approach, not checked
ENTRY_M = 0.07                  # straight pre-grasp entry length tried when the default transit touches the part
ENTRY_DIRS = tuple((0., np.cos(a), np.sin(a)) for a in np.radians(np.arange(0, 360, 45)))   # world y-z plane
RACK_CLEAR_M = 0.003            # body-clearing plans: attached part to every rack box not already touched at rest
RACK_REST_M = 0.003             # boxes this close to the part at the estimate are resting contacts (shelves, wall)
SUPPORT_MARGIN_M = 0.035        # static CoM inside the planned feet's support polygon (sole sphere centres), strokes 2
                                # and regrasp: about 10 N of horizontal hand load at 1.13 m over 337 N (NOTES 22)
HAND_RACK_CLEAR_M = 0.005       # strokes: right hand / wrist to rack boards over lift and withdraw (planner model)
STANCE_RECENTRE = False         # True: the pelvis is re-centred over the feet before the stance (capped at
                                # RECENTRE_MAX_M, NOTES 17); False: plan from the measured stance, no pelvis move
                                # (NOTES 19). With False, a refused stroke-2 plan takes one more SONIC step back.
KEEP_STANCE_PITCH = ('stroke 2',)   # plans that keep the stance waist pitch (no return to the dock pitch); the
                                    # regrasp keeps the dock pitch: the stance pitch lost 2 of 3 regrasp plans offline
                                    # (NOTES 19)
# Dev-only diagnosis switch (env TRIM_SHELF_DIAG, default unset = off), applied from the regrasp phase only:
#   'noexit'   no waist sweep during the regrasp withdraw
#   'recentre' capped pelvis re-centre (RECENTRE_MAX_M) after release 2, before the regrasp image
#   'slow'     regrasp withdraw at half speed
DIAG_CHOICES = ('noexit', 'recentre', 'slow')
# Dev engine-fork evaluator (NOTES 36), default off: TRIM_FORK_VARIANT keeps only that regrasp variant in every
# regrasp plan (re-centre plans included); everything else is unchanged. A forced run replays the recorded one only
# if every recorded regrasp plan call (and re-centre prediction) returned nothing or that variant: check the record.
# Logged rejections differ (the other variants are not tried). Evaluation tool only, never a policy setting.
FORK_CHOICES = ('default', '0.30', '0.40')
# Dev flag regrasp_recentre (NOTES 38), default None: at a regrasp plan before any support re-centre (the first one
# while END_LOOK is off), the default plan alone from the measured stance; 'refused' re-centres (default-first fractions) when it is refused, before any body-clearing variant;
# 'always' re-centres even when it passes, keeping the measured-stance plan when no re-centre fraction plans.
RECENTRE_CHOICES = ('refused', 'always')
# Dev flag recentre_again (NOTES 48), default off: after a re-centre that executed and a refused regrasp plan, one
# further re-centre to the first move's full goal (fraction 1.0 of its shift, RECENTRE_AGAIN), once per run. The
# clearance floor (PART_CLEAR_M) is not changed.
RECENTRE_AGAIN = 1.
SUPPORT_RECENTRE = (.5, .75, 1.)   # regrasp refused (any reason, NOTES 26): one capped pelvis re-centre over the
                                   # planted feet, the smallest fraction of the RECENTRE_MAX_M-capped shift whose plan
                                   # from the planned re-centred stance passes every check, then a new image (NOTES 22)
END_LOOK = False      # front-end look before the regrasp (NOTES 26); off by owner decision (NOTES 28), code kept
END_LOOK_YAWS = (-1.0, -1.3)   # rad, waist yaw tried in this order (offline: -1.0 sees the end on 31/31 frames, NOTES 26)
END_LOOK_VIEW = 1000  # camera-facing near-end CAD samples that must project inside the image at the look pose
END_LOOK_WP = 13      # waypoints of the waist move (each checked)
END_LOOK_S = 1.5      # s, waist move out and back
END_LOOK_SETTLE_S = .5
END_LOOK_BACK_RAD = .02   # max joint error back at the observation posture for keeping the pre-look plan
END_LOOK_IMU_DEG = .5  # pelvis attitude change over the look above this: a new image instead of the old estimate
BOARD_RANK = 0        # stroke-1 board-clearance ranking (policy.Controller; NOTES 26); 0 = off, owner decision (NOTES 28)
RECENTRE_MAX_M = 0.05        # stance re-centring cap (m); 0.048 m passed and 0.064-0.092 m tipped the pelvis (NOTES 16)
STANCE_WAIST_PITCH = -0.20   # rad; the part registers from -0.15 (dev check), the dock observation uses -0.46


def stow_qpos(q, left_arm=None):
    """q (50) with the right arm at the SONIC HOME arm posture (the tracker's own default). The zero arm pose used
    by the navigation ramp puts the fingertips at the rack front from the 0.35 m dock; HOME keeps them about
    0.11 m behind it. The left arm goes to left_arm (the dock observation posture, 0.35 m behind the rack front)
    when given, else keeps its posture: at HOME, or at the pick posture over the SONIC stance, its thumb meets
    the left hip."""
    from .unloaded import sonic
    home = np.asarray(sonic.HOME, float)
    out = np.asarray(q, float).copy()
    out[36:43] = home[22:29]
    if left_arm is not None:
        out[22:29] = left_arm
    return out


class PartClearance:
    """Robot surface samples (every collision geom of the robot except the right hand) against the part CAD at the
    estimated pose; the right hand and wrist are checked separately on the pre-grasp transit (hand_margin).
    Encoders, the plan and the estimate only; no simulator state."""
    def __init__(self, arm, visual):
        m = arm.m
        self.arm, self.visual = arm, visual
        hand = {m.body(b).name for b in range(m.nbody) if m.body(b).name.startswith('right_hand')} | {'right_wrist_yaw_link'}
        self.geoms, self.hand_geoms = [], []
        for g in range(m.ngeom):
            b = m.geom_bodyid[g]
            if m.body_rootid[b] != arm.pelvis or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                continue
            kind, size = m.geom_type[g], m.geom_size[g].astype(float)
            if kind == 7:
                mid = m.geom_dataid[g]
                va, vn, fa, fn = m.mesh_vertadr[mid], m.mesh_vertnum[mid], m.mesh_faceadr[mid], m.mesh_facenum[mid]
                local = _sample_surface(m.mesh_vert[va:va + vn].astype(float), m.mesh_face[fa:fa + fn], 400, g)
            elif kind == 6:
                local = _sample_box(size, 400, g)
            elif kind == 2:
                local = _sample_sphere(size[0], 200)
            elif kind in (3, 5):   # capsule or cylinder: lateral surface and the two ends
                t = np.linspace(0, 2 * np.pi, 24, endpoint=False)
                z = np.linspace(-size[1], size[1], 12)
                T_, Z_ = np.meshgrid(t, z)
                local = np.c_[size[0] * np.cos(T_.ravel()), size[0] * np.sin(T_.ravel()), Z_.ravel()]
                cap = _sample_sphere(size[0], 100)
                local = np.vstack([local, cap + [0, 0, size[1]], cap - [0, 0, size[1]]]) if kind == 3 else local
            else:
                continue
            (self.hand_geoms if m.body(b).name in hand else self.geoms).append((g, local))
        self.names = {g: m.body(m.geom_bodyid[g]).name for g, _ in self.geoms + self.hand_geoms}
        self.part = None

    def _points(self, q, geoms=None):
        d = self.arm.d
        d.qpos[:] = q
        mj.mj_kinematics(self.arm.m, d)
        return [(g, d.geom_xpos[g] + local @ d.geom_xmat[g].reshape(3, 3).T)
                for g, local in (self.geoms if geoms is None else geoms)]

    def config_margin(self, qs, T_world_part):
        """Smallest signed distance (m) to the part at the estimate over whole-body configurations qs: robot geoms
        less PART_CLEAR_M, right hand and wrist less HAND_CLEAR_M (the larger shortfall is reported), and where."""
        if self.part is None:
            self.part = PartSDF(self.visual)
        Ti = np.linalg.inv(np.asarray(T_world_part, float))
        best, where = np.inf, None
        for q in qs:
            for floor, geoms in ((PART_CLEAR_M, self.geoms), (HAND_CLEAR_M, self.hand_geoms)):
                for g, pts in self._points(q, geoms):
                    dist = self.part.min_signed(pts @ Ti[:3, :3].T + Ti[:3, 3], sign_lo=floor) - floor
                    if dist < best:
                        best, where = dist, self.names[g]
        return best, where

    def hand_margin(self, pick, T_world_part):
        """Smallest signed distance (m) from the right hand and wrist to the part at the estimate over the pre-grasp
        transit (PRE_GRASP phases, before the guarded approach, where the hand is meant to touch), and where."""
        if self.part is None:
            self.part = PartSDF(self.visual)
        Ti = np.linalg.inv(np.asarray(T_world_part, float))
        best, where = np.inf, None
        # Waypoints at the measured start posture are skipped: the arm is already there, so no plan can change them.
        here = np.asarray(pick.initial_qpos, float)[7:][pick.arm.order]
        # The final approach onto the pre-grasp (last ENTRY_FINAL waypoints of entry, or of align when there is no
        # entry) has the pre-grasp limit instead (PREGRASP_GRAZE_M inside at most, as pregrasp_depth): only a
        # deeper waypoint there is reported.
        final = 'entry' if any(seg[0] == 'entry' for seg in pick.path) else 'align'
        for name, _, angles, _ in pick.path:
            if name not in PRE_GRASP:
                continue
            body = angles[:-ENTRY_FINAL] if name == final else angles
            tail = angles[len(body):]
            if name != 'entry':
                body = body[::2] if len(body) > 2 else body
            for a, graze in [(a, False) for a in body] + [(a, True) for a in tail]:
                if np.max(np.abs(np.asarray(a) - here)) < START_TOL_RAD:
                    continue
                q = np.empty(50)
                q[:7] = pick.initial_qpos[:7]
                q[7:][pick.arm.order] = a
                for g, pts in self._points(q, self.hand_geoms):
                    dist = self.part.min_signed(pts @ Ti[:3, :3].T + Ti[:3, 3], sign_lo=0. if graze else HAND_CLEAR_M)
                    if graze and dist >= -PREGRASP_GRAZE_M:
                        continue
                    if dist < best:
                        best, where = dist, f'{self.names[g]} in {name}' + (' (final approach)' if graze else '')
        return best, where

    def pregrasp_depth(self, pick, T_world_part):
        """Signed hand-part distance (m, parity sign at any distance) at the first guarded-approach waypoint."""
        if self.part is None:
            self.part = PartSDF(self.visual)
        Ti = np.linalg.inv(np.asarray(T_world_part, float))
        for name, _, angles, _ in pick.path:
            if name == 'guarded approach':
                q = np.empty(50)
                q[:7] = pick.initial_qpos[:7]
                q[7:][pick.arm.order] = angles[0]
                return min(self.part.min_signed(pts @ Ti[:3, :3].T + Ti[:3, 3], sign_lo=0.)
                           for _, pts in self._points(q, self.hand_geoms))
        return np.inf

    def margin(self, pick, T_world_part, stop_below=None):
        """Smallest signed robot-part distance (m) over the planned path and where it occurs. The part is at the
        estimate up to the grip check and moves with the hand (grasp hypothesis) from the lift on. Robot samples are
        mapped into the part frame. With stop_below, returns at the first waypoint below that distance."""
        if self.part is None:
            self.part = PartSDF(self.visual)
        arm = self.arm          # _points runs the kinematics on this model; the hand pose is read from it too
        order = pick.arm.order
        base = pick.initial_qpos[:7]
        H_ph = np.linalg.inv(np.asarray(pick.candidate['T_part_hand'], float))
        T_fixed = np.asarray(T_world_part, float)
        attached = False
        best, where = np.inf, None
        for name, _, angles, _ in pick.path:
            attached = attached or name == 'lift'
            for a in angles[::2] if len(angles) > 2 else angles:
                q = np.empty(50)
                q[:7] = base
                q[7:][order] = a
                points = self._points(q)        # also runs the kinematics for the hand pose
                if attached:
                    H = np.eye(4)
                    H[:3, :3] = arm.d.xmat[arm.hand].reshape(3, 3)
                    H[:3, 3] = arm.d.xpos[arm.hand]
                    T = H @ H_ph
                else:
                    T = T_fixed
                Ti = np.linalg.inv(T)
                for g, pts in points:
                    dist = self.part.min_signed(pts @ Ti[:3, :3].T + Ti[:3, 3])
                    if dist < best:
                        best, where = dist, f'{self.names[g]} in {name}'
                if stop_below is not None and best < stop_below:
                    return best, where
        return best, where

    def rack_margin(self, pick, T_world_part):
        """Smallest distance (m) from the attached part (lift on) to the source-rack boxes of the planning model that
        are farther than RACK_REST_M from the part at the estimate, and the box name. Public map geometry only."""
        if self.part is None:
            self.part = PartSDF(self.visual)
        m, d = self.arm.m, self.arm.d
        S = self.part.V[::max(1, len(self.part.V) // 4000)]
        T0 = np.asarray(T_world_part, float)
        boxes = None
        best, where = np.inf, None
        order = pick.arm.order
        H_ph = np.linalg.inv(np.asarray(pick.candidate['T_part_hand'], float))
        attached = False
        for name, _, angles, _ in pick.path:
            attached = attached or name == 'lift'
            if not attached:
                continue
            for a in angles[::2] if len(angles) > 2 else angles:
                q = np.empty(50)
                q[:7] = pick.initial_qpos[:7]
                q[7:][order] = a
                d.qpos[:] = q
                mj.mj_kinematics(m, d)
                if boxes is None:
                    P0 = S @ T0[:3, :3].T + T0[:3, 3]
                    boxes = []
                    for g in range(m.ngeom):
                        if not (m.geom(g).name or '').startswith('source_') or m.geom_type[g] != 6:
                            continue
                        box = (d.geom_xpos[g].copy(), d.geom_xmat[g].reshape(3, 3).copy(), m.geom_size[g].copy(),
                               m.geom(g).name)
                        if _box_sdf(P0, *box[:3]).min() > RACK_REST_M:
                            boxes.append(box)
                H = np.eye(4)
                H[:3, :3] = d.xmat[self.arm.hand].reshape(3, 3)
                H[:3, 3] = d.xpos[self.arm.hand]
                Tp = H @ H_ph
                P = S @ Tp[:3, :3].T + Tp[:3, 3]
                for c, R, h, n in boxes:
                    v = float(_box_sdf(P, c, R, h).min())
                    if v < best:
                        best, where = v, f'{n} in {name}'
        return best, where

    def check(self, pick, T_world_part):
        """None when every waypoint keeps PART_CLEAR_M, else the reason."""
        dist, where = self.margin(pick, T_world_part, stop_below=PART_CLEAR_M)
        return None if dist >= PART_CLEAR_M else 'part clearance %.1f mm: %s' % (1000 * dist, where)


class _TimedClearance(PartClearance):
    """Dev flag plan_dump only: PartClearance with timers on the queries and the part SDF build. Same results."""
    def __init__(self, arm, visual, timer):
        super().__init__(arm, visual)
        self.timer = timer

    def _query(self, key, fn, pick, T, **kw):
        if self.part is None:
            t1 = perf_counter()
            self.part = PartSDF(self.visual)
            self.timer['sdf'] += perf_counter() - t1
            self.timer['sdf_builds'] += 1
        t0 = perf_counter()
        try:
            return fn(pick, T, **kw)
        finally:
            self.timer[key] += perf_counter() - t0
            self.timer[key + '_calls'] += 1

    def margin(self, pick, T_world_part, stop_below=None):
        return self._query('query', super().margin, pick, T_world_part, stop_below=stop_below)

    def hand_margin(self, pick, T_world_part):
        return self._query('hand', super().hand_margin, pick, T_world_part)

    def pregrasp_depth(self, pick, T_world_part):
        return self._query('pregrasp', super().pregrasp_depth, pick, T_world_part)


def _box_sdf(P, c, R, h):
    loc = np.abs((P - c) @ R) - h
    return np.linalg.norm(np.maximum(loc, 0), axis=1) + np.minimum(loc.max(1), 0)


class PartSDF:
    """Signed distance to the part CAD in the part frame. Magnitude: nearest of the CAD surface samples used by the
    estimator. Sign: ray parity against the CAD triangles (watertight STL), majority of three skewed rays, tested on
    the few points nearest the surface. A single nearest-normal sign flips on thin walls and concave corners (a
    32.6 mm 'penetration' where the parity test gives +1.0 mm outside), so it is not used here.
    Meant for thin-walled parts: only the 4 nearest points are sign-tested, and only between SIGN_LO_M and SIGN_M,
    so values under PART_CLEAR_M are unsigned (they fail either way) and deep interiors are not detected."""
    RAYS = np.array([[1., .013, .007], [.011, 1., .017], [.009, .019, 1.]])
    PRUNE_M = .05      # points farther than this outside the part box are reported as +inf
    SIGN_LO_M = PART_CLEAR_M   # below this a point fails either way: reported unsigned (no ray test)
    SIGN_M = .015      # sign is resolved for distances in [SIGN_LO_M, SIGN_M)

    def __init__(self, visual):
        from scipy.spatial import cKDTree
        from .vision import _cad
        V, _, _ = _cad(str(visual))
        tri = np.fromfile(str(visual), offset=84, dtype=[('n', '<f4', (3,)), ('v', '<f4', (3, 3)),
                                                         ('a', '<u2')])['v'].astype(float)
        self.V = V
        self.tree = cKDTree(V)
        self.lo, self.hi = V.min(0) - self.PRUNE_M, V.max(0) + self.PRUNE_M
        self.v0, self.e1, self.e2 = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        self.tmin, self.tmax = tri.min(1), tri.max(1)
        self.tol = .02 * float(np.max(V.max(0) - V.min(0))) + 1e-4

    def inside(self, pt):
        votes = 0
        for axis, d in enumerate(self.RAYS):
            # Only triangles the ray can reach: it drifts at most 0.02 x span off its axis across the part box.
            o = [i for i in range(3) if i != axis]
            sel = np.all((self.tmin[:, o] <= pt[o] + self.tol) & (self.tmax[:, o] >= pt[o] - self.tol), axis=1)
            e1, e2, v0 = self.e1[sel], self.e2[sel], self.v0[sel]
            h = np.cross(d, e2)
            a = np.einsum('ij,ij->i', e1, h)
            ok = np.abs(a) > 1e-12
            f = 1. / a[ok]
            s = pt - v0[ok]
            u = f * np.einsum('ij,ij->i', s, h[ok])
            qv = np.cross(s, e1[ok])
            v = f * (qv @ d)
            t = f * np.einsum('ij,ij->i', e2[ok], qv)
            votes += int(((u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9)).sum() % 2)
        return votes >= 2

    def min_signed(self, pts, check=4, sign_lo=None):
        keep = np.all((pts >= self.lo) & (pts <= self.hi), axis=1)
        if not keep.any():
            return np.inf
        near = pts[keep]
        d, _ = self.tree.query(near)
        for k in np.argsort(d)[:check]:
            if (self.SIGN_LO_M if sign_lo is None else sign_lo) <= d[k] < self.SIGN_M and self.inside(near[k]):
                return -float(d[k])
        return float(d.min())


def _finite(x, scale, digits):
    """Logged distance: None when the part was beyond every robot sample (inf); the run log is strict JSON (452)."""
    x = float(x)
    return round(scale * x, digits) if np.isfinite(x) else None


def no_grasp_reason(rejected):
    """Stop text naming the clearance checks that refused the planner's candidates."""
    kinds = [k for k, keys in (('robot-part', ('part clearance',)), ('hand-part', ('hand-part', 'pre-grasp hand')),
                               ('part-rack', ('part-rack',)), ('hand-rack', ('hand-rack',)),
                               ('support', ('support margin',)))
             if any(r['reason'].startswith(keys) for r in rejected)]
    return 'no feasible grasp' + (' with ' + ', '.join(kinds) + ' clearance' if kinds else '')


def _axis_rot(axis, angle):
    """Rotation matrix of angle (rad) about a unit axis (Rodrigues)."""
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(angle) * K + (1. - np.cos(angle)) * K @ K


def _fork_key(variant):
    """'default' or the body-clear waist yaw magnitude as '%.2f' (FORK_CHOICES)."""
    return 'default' if variant is None else '%.2f' % abs(variant['torso'][0])


def options_digest(cands):
    """sha256 over the fields the planner reads from each option, in order (dev flag plan_dump; plan_replay checks it)."""
    keys = [dict(id=c.get('id'), T_part_hand=c.get('T_part_hand'), open=c.get('open'), close=c.get('close'),
                 approach_m=c.get('approach_m')) for c in cands]
    return hashlib.sha256(json.dumps(_plain(keys), sort_keys=True).encode()).hexdigest()


def _plain(x):
    """JSON-ready copy of a record value (arrays to lists, numpy scalars to Python numbers)."""
    if isinstance(x, dict):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return _plain(x.tolist())
    if isinstance(x, np.generic):
        return x.item()
    return x


class ShelfRegrasp(Controller):
    def __init__(self, root, order, lib, settings, loco_weights, bank, stroke1=None, regrasp_recentre=None,
                 release2_relax=False, regrasp_squeeze=None, recentre_again=False, lateral_walls=False,
                 lateral_visible_face=False, plan_dump=None, **kw):
        settings = dict(settings or settings_for({}), insert_pull=STROKES[0], hand_rack_clear=HAND_RACK_CLEAR_M,
                        board_rank=BOARD_RANK)
        super().__init__(root, order, lib, settings, **kw)
        self.weights = Path(loco_weights)
        if not self.weights.is_dir():
            raise ValueError('shelf_regrasp needs the SONIC weights directory')
        for c in bank:
            if not {'id', 'T_part_hand', 'open', 'close', 'validated'} <= set(c) or not ('quality' in c or 'sort_score' in c):
                raise ValueError('regrasp bank candidate lacks public grasp keys')
        self.bank = dict(count=len(bank), part_id=lib['part_id'], candidates=list(bank))
        # Dev flag plan_dump (default None, off): one JSON line per Pick call and per plan tick with the policy-side
        # planner inputs, timings and refusals. Written only; the planner never reads the file.
        self.plan_dump = None
        if plan_dump is not None:
            if not Path(plan_dump).is_absolute():
                raise ValueError('plan_dump needs an absolute path')
            self.plan_dump = Path(plan_dump)
            if self.plan_dump.exists() or not self.plan_dump.parent.is_dir():
                raise ValueError('plan_dump file must be new and in an existing directory')
            self.plan_dump.write_text('')
            self._dump_buf, self._dump_seq, self._dump_depth, self._dump_failed = [], 0, 0, False
            self._clr_timer = dict(query=0., query_calls=0, hand=0., hand_calls=0, pregrasp=0., pregrasp_calls=0,
                                   sdf=0., sdf_builds=0)
        # Dev flag stroke-1 set (default None): the public candidates admitted by the generator's robust rack check
        # (grasp_slot.admitted) replace the library at stroke 1 only; stroke 2 keeps ranking the library.
        self.stroke2_lib = self.lib
        if stroke1 is not None:
            if not stroke1:
                raise ValueError('empty stroke-1 set')
            for c in stroke1:
                if not {'id', 'T_part_hand', 'open', 'close', 'validated'} <= set(c) or not ('quality' in c or 'sort_score' in c):
                    raise ValueError('stroke-1 candidate lacks public grasp keys')
            self.lib = dict(count=lib['count'], part_id=lib['part_id'], candidates=list(stroke1))
            self.info['stroke1_set'] = len(stroke1)
        self.support_recentred = False
        self.end_looks = 0
        self.endlook = None
        self.image_shape = None
        self.diag = os.environ.get('TRIM_SHELF_DIAG') or None
        if self.diag not in (None,) + DIAG_CHOICES:
            raise ValueError('unknown TRIM_SHELF_DIAG')
        if self.diag:
            self.info['diag'] = self.diag
        self.fork_variant = os.environ.get('TRIM_FORK_VARIANT') or None
        if self.fork_variant not in (None,) + FORK_CHOICES:
            raise ValueError('unknown TRIM_FORK_VARIANT')
        if self.fork_variant:
            self.info['fork_variant'] = self.fork_variant
        if regrasp_recentre not in (None,) + RECENTRE_CHOICES:
            raise ValueError('unknown regrasp_recentre')
        if regrasp_recentre and self.fork_variant not in (None, 'default'):
            raise ValueError('regrasp_recentre needs TRIM_FORK_VARIANT unset or default')
        self.regrasp_recentre = regrasp_recentre
        if regrasp_recentre:
            self.info['regrasp_recentre'] = regrasp_recentre
        if regrasp_squeeze is not None and not 0. < float(regrasp_squeeze) <= .14:
            raise ValueError('regrasp_squeeze out of range')
        self.regrasp_squeeze = None if regrasp_squeeze is None else float(regrasp_squeeze)
        if regrasp_squeeze is not None:
            self.info['regrasp_squeeze'] = self.regrasp_squeeze
        if not isinstance(release2_relax, bool):
            raise ValueError('release2_relax must be a bool')
        self.release2_relax = release2_relax
        if release2_relax:
            self.info['release2_relax'] = True
        if not isinstance(recentre_again, bool):
            raise ValueError('recentre_again must be a bool')
        if recentre_again and not regrasp_recentre:
            raise ValueError('recentre_again needs regrasp_recentre')
        self.recentre_again = recentre_again
        self.recentre_base = None          # xy goal of the first executed re-centre (its full shift), set on success only
        self.recentre_again_used = False   # the further re-centre is tried at most once per run
        if recentre_again:
            self.info['regrasp_recentre_again'] = True
        # Dev flag lateral_walls (NOTES 54), default off: rack-wall lateral correction of the base at the first pulled
        # image, carried to the prior and the camera; the guarded registration; refusals re-look (LOOKS_MAX) then stop.
        if not isinstance(lateral_walls, bool):
            raise ValueError('lateral_walls must be a bool')
        self.lateral_walls = lateral_walls
        # Dev flag lateral_visible_face (NOTES 55), default off, needs lateral_walls: the wall fit predicts the visible
        # face (wall + offset + side * (t/2 + RESID_M)) instead of the wall centre. Recorded in the lateral events.
        if not isinstance(lateral_visible_face, bool):
            raise ValueError('lateral_visible_face must be a bool')
        if lateral_visible_face and not lateral_walls:
            raise ValueError('lateral_visible_face needs lateral_walls')
        self.lat_visible = lateral_visible_face
        self.lat_walls = None              # rack wall model, read from the policy's rack geoms (set below)
        self.lat_applied = None            # nominal y correction applied at the first pulled image (metres; nominal only)
        self.lat_looks = 0                 # re-looks used in this run
        self._relook = False
        if lateral_walls:
            self.info['lateral_walls'] = True
            if lateral_visible_face:
                self.info['lateral_visible_face'] = True
            self.lat_walls = rack_walls(self.hold.arm.m, self.hold.arm.d, 'source')
            if self.lat_walls is None:
                raise ValueError('lateral_walls: no rack walls in the model')
        self.state = 'stroke 1'
        self.script = None
        self.skill = None
        self.loco_plan = []
        self.loco_act = None
        self.gyro_buf, self.accel_buf = [], []
        self.ms = 0
        self.prior = None
        self.want_depth = False
        self.log = []
        self.fail = ''
        self.part_mass = None
        self.clearance = None

    # ---- helpers ----------------------------------------------------------
    def _q(self, joints):
        q = self.nom.copy()
        q[3:7] = self.imu
        q[7:] = joints
        return q

    def _record(self, **kw):
        self.log.append(dict(t=round(self.t, 3), state=self.state, **kw))
        self.info['shelf'] = self.log

    def _executor(self, q, segments):
        ex = Pick(self.root, self.slot, None, [], start=q)
        ex.path = list(segments)
        ex.index, ex.t = 0, 0.
        ex.target, ex.ff = segments[0][2][0], segments[0][3][0]
        return ex

    def _hand(self, arm, q):
        arm.d.qpos[:] = q
        mj.mj_kinematics(arm.m, arm.d)
        return arm.d.xpos[arm.hand].copy(), arm.d.xmat[arm.hand].reshape(3, 3).copy()

    # ---- release ------------------------------------------------------------
    def _begin_release(self, joints):
        pick = self.pick
        arm = pick.arm
        c = pick.candidate
        q = self._q(joints)
        p, R = self._hand(arm, q)
        # Prior for the re-estimate: the grasp hypothesis at the wrist pose from encoders, lowered by the lift.
        lift = float(arm.ctx['lift_m']) if arm.ctx else .004
        H = np.eye(4)
        H[:3, :3], H[:3, 3] = R, p
        self.prior = H @ np.linalg.inv(np.asarray(c['T_part_hand'], float))
        self.prior[2, 3] -= lift
        self.part_mass = float(arm.ctx['part']['mass_kg']) if arm.ctx else 0.
        try:
            segs = []
            track = []
            qq = q.copy()
            for u in np.linspace(0, 1, 8):
                qq = arm.solve(qq, p - [0., 0., lift * u], R)
                track.append(qq.copy())
            com = (self.prior @ np.r_[np.asarray(arm.ctx['part']['com_m'], float), 1.])[:3] if arm.ctx else p
            masses = np.linspace(.45 * self.part_mass, 0., len(track))
            points = [com + [0., 0., lift * (1. - u)] for u in np.linspace(0, 1, len(track))]
            segs.append(('release lower', .5, *arm.bank(track, masses, points)))
            opened = arm.fingers_q(c['open'])
            hands = []
            for u in np.linspace(0, 1, 10):
                h = track[-1].copy()
                h[-7:] = track[-1][-7:] + u * (opened - track[-1][-7:])
                hands.append(h)
            segs.append(('release open', .6, *arm.bank(hands)))
            near = None
            if self.state == 'release 2':
                clear = self.clearance or PartClearance(arm, cad_path(self.root, self.slot))
                if clear.part is None:
                    clear.part = PartSDF(clear.visual)
                Ti = np.linalg.inv(self.prior)
                near = lambda qx: min(clear.part.min_signed(pts @ Ti[:3, :3].T + Ti[:3, 3], sign_lo=0.)
                                      for _, pts in clear._points(qx, clear.hand_geoms))
            relax = near is not None and getattr(self, 'release2_relax', False)
            back, back_m, raise_m, first = self._retract(arm, hands[-1], p - [0., 0., lift], R, near,
                                                         **({'relax': True} if relax else {}))
            alt = None
            if relax and isinstance(first, tuple):
                first, alt = first
            segs.append(('release retract', 1.4, *arm.bank(back)))
            stow = back[-1].copy()
            stow[36:43] = stow_qpos(back[-1])[36:43]
            path = np.linspace(back[-1], stow, 30)
            segs.append(('stow arm', 1.8, *arm.bank(path)))
            if self.state == 'release 2':
                # Back to the observation torso for the regrasp image (the pick ends with the waist upright).
                look = stow.copy()
                look[19:22] = self._observe_torso()
                segs.append(('observe torso', 1.2, *arm.bank(np.linspace(stow, look, 20))))
            self.script = self._executor(q, segs)
        except Unreachable as exc:
            self._stop('release blocked: ' + str(exc))
            return
        self._record(event='release start', prior_xyz=self.prior[:3, 3].round(4).tolist(), retract_back_m=back_m, retract_raise_m=raise_m,
                     retract_back_first=first, **({'retract_relax': alt} if alt else {}))

    @staticmethod
    def _retract(arm, q, p0, R, near=None, relax=False):
        """Open hand away from the part: raise, then back along -x, with the grasp orientation. The first
        feasible pair in a fixed order is used (the wrist can sit near a stop after a long pull). With near (hand-part
        signed distance of a configuration; release 2), a retract on which the hand comes closer to the part than
        min(RETRACT_CLEAR_M, its distance when open) is skipped, and back-first retracts follow the raise-first
        ones: a raise from under the part's edge lifts it into the board above (seed 438)."""
        why = 'no retract'
        floor = None if near is None else min(RETRACT_CLEAR_M, near(q)) - .0005
        kinds = [(b, r, False) for b in (RETRACT_M, .06) for r in RAISE_M]
        if near is not None:
            kinds += [(b, r, True) for b in (RETRACT_M, .06) for r in RAISE_M]
        kinds = [(b, r, f, None) for b, r, f in kinds]
        if relax and near is not None:
            # Dev flag release2_relax (NOTES 40): tried only after every kind above is refused.
            kinds += [(b, r, True, alt) for alt in RELAX_ALTERNATIVES for b in (RETRACT_M, .06) for r in RAISE_M]
        plain_why = None
        for back_m, raise_m, first, alt in kinds:
            if alt is not None and plain_why is None:
                plain_why = why
            if first:
                f = RETRACT_FIRST_BACK_M
                offs = [[-f * u, 0., 0.] for u in np.linspace(0, 1, 6)]
                offs += [[-f - (back_m - f) * u, 0., raise_m * u] for u in np.linspace(0, 1, 21)[1:]]
            else:
                offs = [[0., 0., raise_m * u] for u in np.linspace(0, 1, 6)]
                offs += [[-back_m * u, 0., raise_m] for u in np.linspace(0, 1, 21)[1:]]
            Rs = [R] * len(offs)
            if alt is not None:
                ramp = [min(1., i / 5.) for i in range(len(offs))]     # over the straight-back part (6 waypoints)
                if alt[0] == 'rot':
                    Rs = [_axis_rot(R[:, alt[1]], alt[2] * u) @ R for u in ramp]
                else:
                    offs = [[o[0], o[1] + alt[2] * u, o[2]] for o, u in zip(offs, ramp)]
            qq, track = q.copy(), []
            try:
                for o, Rk in zip(offs, Rs):
                    qq = arm.solve(qq, p0 + o, Rk)
                    track.append(qq.copy())
            except Unreachable as exc:
                why = str(exc)
                continue
            if np.max(np.abs(np.diff(track, axis=0))) > .28:
                why = 'discontinuous retract'
                continue
            try:
                arm.bank(track)       # rack and self collision: a colliding retract falls through to the next one
            except Unreachable as exc:
                why = str(exc)
                continue
            if floor is not None:
                # Every second waypoint back from the last (6-16 mm apart), stopping at the first below the floor.
                low = next((x for x in (near(t) for t in track[::-2]) if x < floor), None)
                if low is not None:
                    why = 'hand-part %.1f mm in the retract' % (1000 * low)
                    continue
            if alt is not None:
                return track, back_m, raise_m, (first, '%s%s%+.2f' % (alt[0], {0: 'x', 1: 'y'}.get(alt[1], ''), alt[2]))
            return track, back_m, raise_m, first
        if plain_why is not None:
            why = plain_why + '; relaxed alternatives also refused'
        raise Unreachable(why)

    # ---- locomotion -----------------------------------------------------------
    def _begin_loco(self, joints, again=None):
        """SONIC stand, arms, step back STEP_BACK_M and range fit; again=metres: one more step back of that length
        toward the same target range (after a refused stroke-2 plan)."""
        from .locomotion import LocoSkill
        from .unloaded import sonic, _joint_set
        skill = LocoSkill(self.root, self.weights)
        skill.quat = self.imu.copy()
        skill.heading = float(np.arctan2(sonic.rotation(skill.quat)[1, 0], sonic.rotation(skill.quat)[0, 0]))
        skill.yaw_u = skill.heading
        skill.p = np.array(self.nom[:2], float)
        skill.last_range = float(-self.nom[0])
        skill.last_bias = 0.
        skill.last_joints = np.asarray(joints, float).copy()
        self.skill = skill
        self.qa, self.va, self.limits = _joint_set(skill.m)
        # Arm actuators in skill.arm_idx order, as indices into the 43 encoder angles, and their stow targets.
        self.arm_adr = skill.m.jnt_qposadr[skill.m.actuator_trnid[skill.arm_idx, 0]] - 7
        # Hold the arms where they are (hold_arms() indexes encoder-order angles by actuator id).
        skill.job.targetq[skill.arm_idx] = np.asarray(joints, float)[self.arm_adr]
        goal = stow_qpos(self._q(joints), observe_qpos(self.root, self.slot)[22:29])
        hands = np.array(['right_hand_' in skill.m.actuator(i).name for i in skill.arm_idx])
        self.arm_goal = np.where(hands, 0., goal[self.arm_adr + 7])
        self.cd = mj.MjData(skill.m)
        self.loco_plan = ['stand', 'arms', 'step back', 'range']
        if again is None:
            self.target_range = float(-self.nom[0]) + STEP_BACK_M   # the planner's stance: dock range plus STEP_BACK_M
            self.step_request, self.steps = STEP_BACK_M, 0
        else:
            self.step_request = float(again)
        self.range_seed = float(skill.last_range)
        self.range_hits, self.range_frames = [], 0
        self.loco_act = None
        self.gyro_buf, self.accel_buf = [], []
        self.want_depth = True
        self._record(event='step back start', range_seed_m=skill.last_range)

    def _loco_step(self, obs):
        skill = self.skill
        if self.ms % 20 == 0 and self.gyro_buf:
            depth = obs.depth if obs.rgb is None else None
            *_, fallen = skill.block(obs.joints, obs.rates, np.asarray(self.gyro_buf), np.asarray(self.accel_buf),
                                     round(obs.t, 6), depth=depth)
            if fallen:
                self._stop('fall (sensor tilt)')
                return np.zeros(43)
            if depth is not None and self.loco_act is not None and self.loco_act[0] == 'range':
                self._range_frame(obs.joints, depth)
            self._loco_advance(obs)
        self.cd.qpos[7:] = obs.joints
        self.cd.qvel[6:] = obs.rates
        tau = skill.job.kp * (skill.job.targetq - self.cd.qpos[self.qa]) - skill.job.kd * self.cd.qvel[self.va]
        return np.clip(tau, self.limits[:, 0], self.limits[:, 1])

    def _loco_advance(self, obs):
        skill = self.skill
        if self.loco_act is not None:
            kind, t0, q0 = self.loco_act
            if kind == 'stand':
                if self.t - t0 < STAND_S:
                    return
            elif kind == 'arms':
                # Right arm to the stow posture, right hand open to zero, left arm to its observation posture (stow_qpos).
                frac = float(np.clip((self.t - t0) / ARM_RAMP_S, 0., 1.))
                skill.job.targetq[skill.arm_idx] = q0 * (1. - frac) + self.arm_goal * frac
                if frac < 1.:
                    return
            elif kind == 'step back':
                if skill.mode not in ('done', 'failed'):
                    return
                res = skill.result
                self._record(event='step back end', **{k: (round(v, 4) if isinstance(v, float) else v) for k, v in res.items()})
                if not res['ok'] and res['reason'] != 'settle timeout':
                    self._stop('step back: ' + res['reason'])
                    return
                # A settle timeout after the move is accepted: SONIC keeps creeping while standing in this posture,
                # and the encoder PD stance that follows plants the feet. The range fit below gives the stance.
                # Leg odometry seeds the range gate only; x is re-anchored on the rack front below.
                self.range_seed = float(skill.last_range) + max(0., -float(res['forward_m']))
            elif kind == 'range':
                if len(self.range_hits) < RANGE_HITS and self.range_frames < RANGE_FRAMES:
                    return
                if len(self.range_hits) < RANGE_HITS:
                    self._record(event='rack range', ok=False, frames=self.range_frames, hits=len(self.range_hits))
                    self._stop('rack front not found after the step back')
                    return
                hits = np.asarray(self.range_hits[-RANGE_HITS:])
                r = np.median(hits, axis=0)
                skill.last_range, skill.last_bias = float(r[0]), float(r[1])
                self._reanchor(skill, 0, -float(r[0]))
                # y from the lateral edge of the same fit (the rack's +y end post), when it is that post and agrees
                # with odometry within Y_GATE_M; otherwise leg odometry.
                odo_y, post = float(skill.p[1]), self._post_y()
                y_vis = None if post is None else post - float(r[2])
                use = (y_vis is not None and abs(y_vis - odo_y) < Y_GATE_M and np.ptp(hits[:, 2]) < .01)
                if use:
                    self._reanchor(skill, 1, y_vis)
                self._record(event='rack range', ok=True, frames=self.range_frames, hits=len(self.range_hits),
                             range_seed_m=round(self.range_seed, 4), rack_range_m=round(float(r[0]), 4),
                             plane_bias_rad=round(float(r[1]), 5), odometry_y_m=round(odo_y, 4),
                             edge_y_m=None if y_vis is None else round(y_vis, 4), y_source='rack edge' if use else 'odometry',
                             target_range_m=round(self.target_range, 4), steps=self.steps)
                # The stance is taken after the capped re-centring (RECENTRE_MAX_M): compare that range with the target.
                qm = self._measured_pose(obs.joints, r[0], skill.p[1], r[1])
                centred = -float(qm[0] + self._recentre(qm)[0])
                self.log[-1]['centred_range_m'] = round(centred, 4)
                short = self.target_range - centred
                if STANCE_RECENTRE and short > RANGE_TOL_M and self.steps < MAX_STEPS:
                    # Closed loop on the measured range: step back again for the shortfall (odometry stop).
                    self.step_request = short
                    self.range_hits, self.range_frames = [], 0
                    self.loco_plan = ['step back', 'range']
                else:
                    self.want_depth = False
                    self._begin_stance(obs.joints)
                    return
            self.loco_act = None
        if not self.loco_plan:
            return
        kind = self.loco_plan.pop(0)
        if kind == 'step back':
            # Odometry step back at BACK_SPEED (0.20 m/s, the lowest characterised backward command that moves).
            # The visual step back is not used here: from the 0.35 m dock the SONIC stance sees too little rack front.
            skill.step_back(self.step_request)
            self.steps += 1
        self.loco_act = (kind, self.t, np.asarray(obs.joints, float)[self.arm_adr])

    @staticmethod
    def _reanchor(skill, axis, value):
        """Set odometry axis to value. The stance-foot anchor moves with it: LocoSkill recomputes p from the
        anchor at every block, so writing p alone is undone on the next block."""
        delta = np.zeros(2)
        delta[axis] = float(value) - float(skill.p[axis])
        skill.p = skill.p + delta
        if skill.anchor is not None:
            skill.anchor = skill.anchor + delta

    def _range_frame(self, joints, depth):
        """One head-depth rack-front fit after the step back (same fit and view model as the visual step back)."""
        from .unloaded_dock import rack_front
        skill = self.skill
        self.range_frames += 1
        skill.vd.qpos[:] = 0.
        skill.vd.qpos[2] = skill.height
        skill.vd.qpos[3:7] = skill.quat
        skill.vd.qpos[7:] = joints
        hit = rack_front(skill.m, skill.vd, depth, self.range_seed, 0., noise_spec=skill.noise_spec)
        if hit is not None and abs(hit[0] - self.range_seed) < RANGE_GATE_M:
            self.range_hits.append((float(hit[0]), float(hit[1]), float(hit[2])))

    def _post_y(self):
        """Design +y outer face of the source rack front posts (static geometry in the policy's model), or None when
        the dock is not beyond that end: rack_front's lateral edge is then not this post."""
        arm = self.hold.arm
        arm.d.qpos[:] = self.nom
        mj.mj_kinematics(arm.m, arm.d)
        faces = [arm.d.geom_xpos[g, 1] + (np.abs(arm.d.geom_xmat[g].reshape(3, 3)) @ arm.m.geom_size[g])[1]
                 for g in range(arm.m.ngeom) if (arm.m.geom(g).name or '').startswith('source_post')]
        if not faces or observe_qpos(self.root, self.slot)[1] <= max(faces):
            return None
        return float(max(faces))

    def _observe_torso(self):
        """Waist yaw, roll, pitch for the pulled-part images: the dock observation torso with the lean limited."""
        w = observe_qpos(self.root, self.slot)[19:22].copy()
        w[2] = max(w[2], STANCE_WAIST_PITCH)
        return w

    def _feet_mid(self, q):
        """Mean ankle xy of q on the policy's kinematic model."""
        arm = self.hold.arm
        arm.d.qpos[:] = q
        mj.mj_kinematics(arm.m, arm.d)
        return arm.d.xpos[arm.feet, :2].mean(axis=0)

    def _dock_offset(self):
        """Pelvis xy minus mean ankle xy at the nominal dock observation stance (feet square under the pelvis)."""
        q = observe_qpos(self.root, self.slot)
        return q[:2] - self._feet_mid(q)

    def _recentre(self, q, force=False):
        """Pelvis xy move toward the dock offset over the mean ankle position, capped at RECENTRE_MAX_M (the stance
        is then planned from where the pelvis ends; a larger shift tips the pelvis over planted feet)."""
        if not (STANCE_RECENTRE or force):
            return np.zeros(2)
        shift = self._feet_mid(q) + self._dock_offset() - q[:2]
        n = float(np.linalg.norm(shift))
        return shift * min(1., RECENTRE_MAX_M / n) if n > 0 else shift

    def _measured_pose(self, joints, range_m, y, bias):
        q = self.nom.copy()
        q[:2] = [-float(range_m), float(y)]
        dq = np.array([np.cos(bias / 2), 0., 0., np.sin(bias / 2)])
        quat = np.empty(4)
        mj.mju_mulQuat(quat, dq, self.imu)
        q[3:7] = quat / np.linalg.norm(quat)
        q[7:] = joints
        arm = self.hold.arm
        arm.d.qpos[:] = q
        mj.mj_kinematics(arm.m, arm.d)
        soles = np.isin(arm.m.geom_bodyid, arm.feet) & (arm.m.geom_type == mj.mjtGeom.mjGEOM_SPHERE)
        q[2] -= np.min(arm.d.geom_xpos[soles, 2] - arm.m.geom_size[soles, 0])
        return q

    def _begin_recentre(self, joints):
        """Diagnosis 'recentre' only: capped pelvis re-centre over the planted feet from the current estimate, before
        the regrasp image (same leg planner and timing as the stance transition)."""
        from .approach_align import _plan
        arm = self.hold.arm
        q = self._q(joints)
        shift = self._recentre(q, force=True)
        why = 'no plan'
        for fraction in (1., .75, .5):          # as the stance transition
            goal = q.copy()
            goal[:2] = q[:2] + fraction * shift
            try:
                path = _plan(arm, q, goal)
                ramp = arm.bank(path)
                self.script = self._executor(q, [('regrasp re-centre', STANCE_S, *ramp),
                                                 ('regrasp re-centre settle', STANCE_SETTLE_S, ramp[0][-1:],
                                                  ramp[1][-1:])])
            except Unreachable as exc:
                why = str(exc)
                continue
            break
        else:
            self._stop('regrasp re-centre blocked: ' + why)
            return
        self.nom = path[-1].copy()
        self.state = 'recentre'
        self._record(event='regrasp re-centre', shift_xy=(goal[:2] - q[:2]).round(4).tolist())

    # ---- stance re-entry ---------------------------------------------------
    def _begin_stance(self, joints):
        self.lat_applied = None             # a new stance is measured again (dev flag lateral_walls)
        skill = self.skill
        arm = self.hold.arm
        from .approach_align import _plan
        q = self._measured_pose(joints, skill.last_range, skill.p[1], skill.last_bias)
        self.imu = q[3:7].copy()
        # SONIC ends with the feet staggered (up to about 0.1 m) and the pelvis off their centre. Re-centre the
        # pelvis over the mean ankle position with the dock offset, feet planted (leg IK, as the aligned approach),
        # then take the observation torso (lean limited, see STANCE_WAIST_PITCH).
        shift = self._recentre(q)
        why = 'no stance'
        for fraction in (1., .75, .5):
            for z in (.779, .772, .764):
                goal = q.copy()
                goal[:2] = q[:2] + fraction * shift
                goal[2] = min(q[2], z)
                goal[19:] = observe_qpos(self.root, self.slot)[19:]
                goal[19:22] = self._observe_torso()
                goal[-7:] = q[-7:]
                try:
                    path = _plan(arm, q, goal)
                    ramp = arm.bank(path)
                    self.script = self._executor(q, [('stance transition', STANCE_S, *ramp),
                                                     ('stance settle', STANCE_SETTLE_S, ramp[0][-1:], ramp[1][-1:])])
                except Unreachable as exc:
                    why = str(exc)
                    continue
                self.nom = path[-1].copy()
                self.skill = None
                self.state = 'stance'
                self._record(event='stance estimate', base_xy=q[:2].round(4).tolist(), base_z=round(float(q[2]), 4),
                             centred_xy=self.nom[:2].round(4).tolist(), centred_z=round(float(self.nom[2]), 4),
                             centre_fraction=fraction)
                return
        self._stop('stance transition blocked: ' + why)

    # ---- observe and plan ---------------------------------------------------
    def _lateral(self, obs):
        """Wall lateral fit on this image. First image: correct the stance nominal y by the measured error.
        Later images: the residual must agree within LAT_AGREE_M. Returns a refusal reason, or '' when usable."""
        q = self._q(obs.joints)
        spec = make_spec(self.root, self.slot, q, obs.t, obs.frame_s)
        K = np.asarray(intrinsics(obs.depth.shape))
        fit = fit_walls(obs.depth, K, np.asarray(spec['T_camera_rack']), self.lat_walls, visible_face=self.lat_visible)
        rec = {k: fit.get(k) for k in ('ok', 'reason', 'w_m', 'face_term_m', 'e_m', 'spread_mm', 'walls', 'margin_mm')}
        self._record(event='lateral walls', frame_s=obs.frame_s, fit='visible_face' if self.lat_visible else 'legacy',
                     **{k: (round(v, 5) if isinstance(v, float) else v) for k, v in rec.items()})
        if not fit['ok']:
            return 'lateral: ' + fit['reason']
        if self.lat_applied is None:
            dy = -float(fit['e_m'])
            self.nom[1] += dy                # the stance nominal only; the release-2 prior inherits it at release 2
            self.lat_applied = dy
            self._record(event='lateral correction', dy_m=round(dy, 5), y_source='rack walls')
            return ''
        if abs(float(fit['e_m'])) > LAT_AGREE_M:
            return 'lateral: residual %.1f mm after the correction' % (1000 * float(fit['e_m']))
        return ''

    def _look_again(self, reason):
        """A refusal means look again (LOOKS_MAX times), then stop. Returns True when a new image is requested."""
        if self.lat_looks < LOOKS_MAX:
            self.lat_looks += 1
            self._record(event='pulled re-look', n=self.lat_looks, reason=reason)
            self._relook = True
            return True
        self._stop('pulled-part estimate refused: ' + reason + ' (re-looks used)')
        return False

    def _observe_pulled(self, obs):
        if self.lateral_walls:
            why = self._lateral(obs)
            if why:
                self._look_again(why)
                return
        q = self._q(obs.joints)
        spec = make_spec(self.root, self.slot, q, obs.t, obs.frame_s)
        res = estimate_pulled(obs.rgb, obs.depth, spec, self.prior, guard=self.lateral_walls)
        rec = {k: res.get(k) for k in ('ok', 'reason', 'points', 'median_mm', 'inlier_fraction', 'prior_shift_mm',
                                       'prior_rot_deg', 'elapsed_ms', 'tied_span_mm', 'along_shift_mm')}
        if not res['ok']:
            self._record(event='pulled estimate', **rec)
            if self.lateral_walls:
                self._look_again(res['reason'])
                return
            self._stop('pulled-part estimate refused: ' + res['reason'])
            return
        T = np.linalg.inv(np.asarray(spec['T_camera_rack'])) @ np.asarray(res['T_camera_part'])
        self._record(event='pulled estimate', T_world_part=T.round(5).tolist(), frame_s=obs.frame_s, **rec)
        self.image_shape = obs.depth.shape
        if getattr(self, 'plan_dump', None) is not None:
            self._estimate_quality = dict(rec)   # dump only: the pulled fit's quality fields (no covariance)
        self._plan_next(T, q, obs.joints)

    def _plan_next(self, T, q, joints):
        """Dev flag plan_dump: flushes the dump lines of this tick at every exit; otherwise the plain planner."""
        if getattr(self, 'plan_dump', None) is None:
            return self._plan_next_impl(T, q, joints)
        self._dump_depth += 1
        try:
            return self._plan_next_impl(T, q, joints)
        finally:
            self._dump_depth -= 1
            self._dump_flush(self._dump_depth)

    def _plan_next_impl(self, T, q, joints):
        """Plan the next stroke (observe 2) or the regrasp (observe 3) at the estimate T from the measured q."""
        self._plan_t0 = perf_counter()
        self._plan_deadline = self._plan_t0 + PLAN_TIME_STOP_S   # safety stop for the whole tick
        self._plan_calls = 0
        if getattr(self, 'plan_dump', None) is not None:
            self._tick_clr0 = dict(self._clr_timer)
        if self.state == 'observe 2':
            options = rank(self.stroke2_lib, T, limit=max(8, len(self.stroke2_lib['candidates'])))
            kw, nxt = dict(insert_pull_m=STROKES[1], hand_rack_clear_m=HAND_RACK_CLEAR_M,
                           support_margin_m=SUPPORT_MARGIN_M), 'stroke 2'
        else:
            options = rank(self.bank, T, limit=max(8, len(self.bank['candidates'])))
            kw, nxt = dict(pull_m=FINAL_PULL_M, grip_monitor=GRIP_MONITOR, support_margin_m=SUPPORT_MARGIN_M), 'regrasp'
            if getattr(self, 'regrasp_squeeze', None) is not None:
                kw['squeeze_rad'] = self.regrasp_squeeze      # dev flag regrasp_squeeze (NOTES 42)
            if self.diag == 'noexit':
                kw['exit_sweep'] = False
            elif self.diag == 'slow':
                kw['withdraw_scale'] = 2.
        # The planner's collision model has no part body. Each planned path is also checked against the CAD at the
        # estimated pose (attached to the hand from the lift on); a candidate that passes the planner but not this
        # check is dropped and the planner runs again on the remaining ranked options.
        if self.clearance is None:
            self.clearance = (_TimedClearance(self.hold.arm, cad_path(self.root, self.slot), self._clr_timer)
                              if getattr(self, 'plan_dump', None) is not None else PartClearance(self.hold.arm, cad_path(self.root, self.slot)))
        self.info.pop('plan_variant', None)
        self.info.pop('plan_clearance_m', None)
        best = None
        if nxt == 'regrasp' and getattr(self, 'regrasp_recentre', None) and not self.support_recentred and \
                self.diag is None and getattr(self, 'steps', 0) < MAX_STEPS:
            best, rejected = self._plan_variants(T, options, q, kw, nxt, default_only=True)
            if (best is None and rejected) or self.regrasp_recentre == 'always':
                self.support_recentred = True
                self._record(event='re-centre first', mode=self.regrasp_recentre, measured_default=best is not None)
                if self._support_recentre(joints, T, options, kw, default_first=True):
                    return
        if best is None:
            best, rejected = self._plan_variants(T, options, q, kw, nxt)
        self.pick = best[0] if best else None
        if best:
            self.info['plan_variant'], self.info['plan_clearance_m'] = best[1], _finite(best[2], 1., 4)
        self.info['rejected'] = rejected
        if self.pick is None or self.pick.candidate is None:
            self._record(event='plan', ok=False, plan_calls=getattr(self, '_plan_calls', 0), plan_s=round(perf_counter() - getattr(self, '_plan_t0', perf_counter()), 3),
                         rejected=[(r.get('variant'), r.get('id'), r['reason'][:70]) for r in rejected][:20])
            if nxt == 'stroke 2' and self._step_again(joints):
                return
            if nxt == 'regrasp' and self._recentre_due(rejected):
                self.support_recentred = True
                if self._support_recentre(joints, T, options, kw):
                    return
            if nxt == 'regrasp' and getattr(self, 'recentre_again', False) and self._recentre_again_due(rejected):
                self.recentre_again_used = True
                if self._support_recentre(joints, T, options, kw, again=True):
                    return
            err = next((r['reason'] for r in rejected if r['reason'].startswith(('planning error', 'planning budget'))), None)
            self._stop(f'{nxt}: ' + (err or no_grasp_reason(rejected)))
            return
        self.info['candidate'] = self.pick.candidate['id']
        entry = self.pick.arm.entry_offset
        self._record(event='plan', ok=True, plan_calls=getattr(self, '_plan_calls', 0), plan_s=round(perf_counter() - getattr(self, '_plan_t0', perf_counter()), 3), candidate=self.pick.candidate['id'], variant=best[1],
                     entry_offset_m=None if entry is None else np.round(entry, 4).tolist(),
                     clearance_mm=_finite(best[2], 1000., 1),
                     part_clearance_rejects=[(r.get('id'), r['reason'][:70]) for r in rejected if 'part clearance' in r['reason']])
        if nxt == 'regrasp' and self._begin_end_look(q, T):
            return
        self.state = nxt

    # ---- front-end look (NOTES 26) -------------------------------------------
    def _waist_path(self, q0, q1, T, back=False):
        """Checked waist move q0 -> q1 at the planted stance: planner collision and static torque (bank), support
        margin, robot-part and hand-part clearance at the estimate T, at every waypoint but the measured start (and,
        back=True, the end: the posture the robot held before the look). Returns (ramp, None) or (None, why)."""
        arm = self.hold.arm
        path = np.linspace(q0, q1, END_LOOK_WP)
        try:
            ramp = arm.bank(path)
        except Unreachable as exc:
            return None, 'blocked: ' + str(exc)[:50]
        sm, _ = support_margin(arm, q0, [('end look', 0., ramp[0], None)], None)
        if sm < SUPPORT_MARGIN_M:
            return None, 'support margin %.1f mm' % (1000 * sm)
        dist, where = self.clearance.config_margin(path[1:-1] if back else path[1:], T)
        if dist < 0:
            return None, 'part clearance %.1f mm short at %s' % (-1000 * dist, where)
        return ramp, None

    def _begin_end_look(self, q, T):
        """Once per run, after a regrasp plan at the estimate T: turn the waist so the part's near end is in the head
        image (smallest END_LOOK_YAWS turn whose predicted view and checked path pass), image, fit the end along the
        long axis, turn back, and plan again at the corrected estimate. False (plan kept) when off, already used or
        no look pose passes."""
        if not END_LOOK or self.end_looks >= 1 or self.diag is not None:
            return False
        tried = []
        for yaw in END_LOOK_YAWS:
            ql = q.copy()
            ql[19] = yaw
            n = end_in_view(make_spec(self.root, self.slot, ql, self.t, self.t), T, self.image_shape)
            if n < END_LOOK_VIEW:
                tried.append((yaw, 'near end in view %d' % n))
                continue
            ramp, why = self._waist_path(q, ql, T)
            if ramp is None:
                tried.append((yaw, why))
                continue
            self.end_looks += 1
            self.endlook = dict(T=T, q=q.copy(), imu=self.imu.copy(), yaw=yaw, pick=self.pick,
                                plan={k: self.info.pop(k, None) for k in ('candidate', 'plan_variant', 'plan_clearance_m')})
            self.script = self._executor(q, [('end look', END_LOOK_S, *ramp),
                                             ('end look settle', END_LOOK_SETTLE_S, ramp[0][-1:], ramp[1][-1:])])
            self.pick = None
            self.state = 'end look'
            self._record(event='end look', yaw=yaw, view_samples=n, tried=tried)
            return True
        self._record(event='end look', yaw=None, tried=tried)
        return False

    def _end_image(self, obs):
        """Near-end fit on the look image; then the checked waist move back to the observation posture."""
        q = self._q(obs.joints)
        T0 = self.endlook['T']
        res = fit_front_end(obs.depth, make_spec(self.root, self.slot, q, obs.t, obs.frame_s), T0)
        T1 = T0.copy()
        if res['ok']:
            T1[:3, 3] += res['delta_m'] * T0[:3, 0]
        self.endlook['T1'], self.endlook['fit_ok'] = T1, bool(res['ok'])
        self._record(event='end fit', **{k: res.get(k) for k in ('ok', 'reason', 'delta_mm', 'points', 'samples',
                                                                  'cost', 'rise', 'near_end', 'elapsed_ms')})
        q_back = q.copy()
        q_back[7:] = self.endlook['q'][7:]
        ramp, why = self._waist_path(q, q_back, T1, back=True)    # at the best estimate only
        if ramp is None:
            self._stop('end look return blocked: ' + why)
            return
        self.script = self._executor(q, [('end look return', END_LOOK_S, *ramp),
                                         ('end look return settle', END_LOOK_SETTLE_S, ramp[0][-1:], ramp[1][-1:])])
        self.state = 'end return'

    def _end_return(self, obs):
        """Back at the observation posture: plan at the corrected estimate, or take a new image when the pelvis
        attitude changed over the look (the first estimate is then stale). True when a new image is requested."""
        a, b = self.endlook['imu'], self.imu
        turned = float(np.degrees(2 * np.arccos(min(1., abs(float(np.dot(a, b)) / (np.linalg.norm(a) * np.linalg.norm(b)))))))
        self.state = 'observe 3'
        self._record(event='end look return', pelvis_turn_deg=round(turned, 3))
        if turned > END_LOOK_IMU_DEG:
            self._record(event='recapture request')
            return True
        back = float(np.max(np.abs(np.asarray(obs.joints, float) - self.endlook['q'][7:])))
        if not self.endlook['fit_ok'] and back < END_LOOK_BACK_RAD:
            # Fit refused (estimate unchanged) and the posture is back: the plan made before the look is kept.
            self.pick = self.endlook['pick']
            self.info.update({k: v for k, v in self.endlook['plan'].items() if v is not None})
            self._record(event='plan kept', candidate=self.pick.candidate['id'], joint_return_rad=round(back, 4))
            self.state = 'regrasp'
            return False
        self._plan_next(self.endlook['T1'], self._q(obs.joints), obs.joints)
        return False

    def _pick(self, *args, **kw):
        """Pick call. With plan_dump off this is exactly Pick(*args, **kw)."""
        if getattr(self, 'plan_dump', None) is None:
            return Pick(*args, **kw)
        timing = dict(ik=0., ik_calls=0, path=0., path_calls=0, cand={})
        t0 = perf_counter()
        try:
            pick = Pick(*args, timing=timing, **kw)
        except (Unreachable, ValueError) as exc:
            self._dump_call(args, kw, timing, perf_counter() - t0, None, str(exc)[:160])
            raise
        self._dump_call(args, kw, timing, perf_counter() - t0, pick, None)
        return pick

    def _dump_call(self, args, kw, timing, wall, pick, error):
        """Buffers one Pick record; the clearance is attached later and the lines are written at the tick exit."""
        if getattr(self, '_dump_failed', True):
            return
        try:
            self._dump_seq += 1
            options = args[3]
            rec = dict(kind='pick', seq=self._dump_seq, slot=self.slot, t=getattr(self, 't', None), state=self.state,
                       call=getattr(self, '_plan_calls', None), estimate=args[2], q=kw.get('start'),
                       options=[c.get('id') for c in options], options_sha=options_digest(options),
                       settings={k: v for k, v in kw.items() if k != 'start'},
                       estimate_quality=getattr(self, '_estimate_quality', None),
                       support_recentred=bool(getattr(self, 'support_recentred', False)),
                       regrasp_recentre=getattr(self, 'regrasp_recentre', None),
                       budget=dict(max_plan_calls=MAX_PLAN_CALLS, plan_time_stop_s=PLAN_TIME_STOP_S, part_tries=PART_TRIES),
                       wall_s=round(wall, 4), timing=timing, error=error, clearance_m=None,
                       refusals=[dict(id=r.get('id'), reason=str(r.get('reason'))[:160])
                                 for r in (pick.rejected if pick is not None else [])],
                       chosen=pick.candidate.get('id') if pick is not None and pick.candidate is not None else None)
            self._dump_buf.append((rec, pick))
        except Exception as exc:   # the dump never changes the plan
            self._dump_fail(exc)

    def _dump_mark(self, pick, dist):
        """Attaches the robot-part clearance of this Pick call (the value the policy checked) to its record."""
        if getattr(self, 'plan_dump', None) is None or getattr(self, '_dump_failed', True):
            return
        for rec, p in self._dump_buf:
            if p is pick:
                # a non-finite clearance (no part sample in range) is recorded as null and not compared
                rec['clearance_m'] = float(dist) if dist is not None and np.isfinite(dist) else None

    def _dump_flush(self, depth):
        """Writes this tick's Pick records, then one tick record (outermost exit writes the whole tick)."""
        buf = getattr(self, '_dump_buf', None)
        if getattr(self, '_dump_failed', True) or buf is None:
            if buf is not None:
                self._dump_buf = []
            return
        pick = self.pick
        chosen = [rec['seq'] for rec, p in buf if p is pick and pick is not None and pick.candidate is not None]
        base = getattr(self, '_tick_clr0', None) or dict(self._clr_timer)
        now = dict(self._clr_timer)
        clr = {k: round(now[k] - base.get(k, 0), 6) for k in now}
        for rec, _p in buf:
            self._dump_line(rec)
        self._dump_buf = []
        self._dump_line(dict(kind='tick', slot=self.slot, t=getattr(self, 't', None), state=self.state, depth=depth,
                             ok=bool(chosen), chosen_seq=chosen[-1] if chosen else None,
                             candidate=pick.candidate.get('id') if chosen else None,
                             variant=self.info.get('plan_variant'), clearance_m=self.info.get('plan_clearance_m'),
                             plan_calls=getattr(self, '_plan_calls', 0),
                             plan_s=round(perf_counter() - getattr(self, '_plan_t0', perf_counter()), 4),
                             clearance_timer=clr))

    def _dump_line(self, rec):
        if getattr(self, '_dump_failed', True):
            return
        try:
            with self.plan_dump.open('a') as f:
                f.write(json.dumps(_plain(rec), sort_keys=True) + '\n')
        except Exception as exc:   # disk or path failure: stop dumping, keep planning
            self._dump_fail(exc)

    def _dump_fail(self, exc):
        if not getattr(self, '_dump_failed', True):
            print('plan_dump disabled: %s' % exc, file=sys.stderr, flush=True)
        self._dump_failed = True

    def _plan_variants(self, T, options, q, kw, nxt, default_only=False):
        """The default plan, then (regrasp, default refused) the body-clearing variants; the variant plan with the
        largest robot-part clearance. default_only (dev flag regrasp_recentre): the default plan alone. Returns
        ((pick, label, clearance) or None, rejections)."""
        rejected = []
        try:
            variants = [None] + (self._body_clear_variants(T, q) if nxt == 'regrasp' and not default_only else [])
        except (KeyError, ValueError) as exc:
            variants = [None]
            self._record(event='body-clear variants unavailable', reason=str(exc)[:70])
        if nxt == 'regrasp' and getattr(self, 'fork_variant', None):
            variants = [v for v in variants if _fork_key(v) == self.fork_variant]
            if not variants:
                self._record(event='fork variant unavailable', variant=self.fork_variant)
                rejected.append({'id': None, 'reason': 'fork variant unavailable', 'variant': self.fork_variant})
        best = None
        for variant in variants:
            if _over_plan_budget(self):
                # defined refusal: the plan is not finished in the budget; the caller treats it as a failed plan
                self._record(event='plan time budget', budget_state=_over_plan_budget(self), calls=getattr(self, '_plan_calls', 0),
                             variants_done=variants.index(variant), wall_s=round(perf_counter(), 3))
                rejected.append({'id': None, 'reason': 'planning budget exceeded (%s)' % _over_plan_budget(self)})
                break
            label = 'default' if variant is None else 'body-clear yaw %.2f lat %.3f' % (variant['torso'][0],
                                                                                         variant['lat_m'])
            try:
                pick, rej, dist = self._plan_clear(T, list(options), q, dict(kw, body_clear=variant))
            except (Unreachable, ValueError, KeyError) as exc:
                pick, rej, dist = None, [{'id': None, 'reason': 'planning error: ' + str(exc)}], None
            rejected += [dict(r, variant=label) for r in rej]
            if pick is None:
                continue
            if best is None or dist > best[2]:
                best = (pick, label, dist)
            if variant is None:
                break      # the default plan keeps the clearance: no body-clearing move
        return best, rejected

    def _recentre_due(self, rejected):
        """Support re-centre trigger after a refused regrasp plan: any refusal (support, reach or clearance), once per
        run, with no diagnosis set, counted as a move within MAX_STEPS (NOTES 26)."""
        return bool(rejected) and not self.support_recentred and self.diag is None and \
            getattr(self, 'steps', 0) < MAX_STEPS

    def _recentre_again_due(self, rejected):
        """Dev flag recentre_again (NOTES 48): a refused regrasp plan after a re-centre that executed, once per run,
        with no diagnosis set and within MAX_STEPS."""
        return bool(rejected) and getattr(self, 'recentre_again', False) and \
            getattr(self, 'recentre_base', None) is not None and not getattr(self, 'recentre_again_used', False) and \
            self.diag is None and getattr(self, 'steps', 0) < MAX_STEPS

    def _support_recentre(self, joints, T, options, kw, default_first=False, again=False):
        """Regrasp refused from the measured stance (any reason): capped pelvis re-centre over the planted
        feet (leg IK, as the stance transition) by the smallest SUPPORT_RECENTRE fraction whose regrasp plan from the
        planned re-centred stance, at the same estimate, passes every check; then a new image and plan. True when
        started (once per run)."""
        from .approach_align import _plan
        arm = self.hold.arm
        q = self._q(joints)
        if again:
            # dev flag recentre_again (NOTES 48): the remaining move to the first move's full goal, fraction 1.0
            if getattr(self, 'recentre_base', None) is None:
                return False
            shift = self.recentre_base - q[:2]
            if float(np.linalg.norm(shift)) < .002:
                self._record(event='support re-centre', again=True, fraction=None, tried=[(0., 'already at the goal')])
                return False
            if float(np.linalg.norm(shift)) > RECENTRE_MAX_M:
                self._record(event='support re-centre', again=True, fraction=None, tried=[(0., 'beyond the re-centre cap')])
                return False
            order = [(RECENTRE_AGAIN, True), (RECENTRE_AGAIN, False)]
        else:
            shift = self._recentre(q, force=True)
            if float(np.linalg.norm(shift)) < .002:
                self._record(event='support re-centre', fraction=None, tried=[(0., 'pelvis already centred')])
                return False
            # default_first (dev flag regrasp_recentre): every fraction with the default plan alone, then as before.
            passes = [(f, True) for f in SUPPORT_RECENTRE] if default_first else []
            order = passes + [(f, False) for f in SUPPORT_RECENTRE]
        tried = []
        for fraction, only in order:
            if _over_plan_budget(self):
                self._record(event='support re-centre', fraction=None, tried=tried + [(fraction, 'planning budget')],
                             budget=_over_plan_budget(self), calls=getattr(self, '_plan_calls', 0), wall_s=round(perf_counter(), 3))
                return False
            goal = q.copy()
            goal[:2] = q[:2] + fraction * shift
            try:
                path = _plan(arm, q, goal)
                ramp = arm.bank(path)
            except Unreachable as exc:
                tried.append((fraction, 'blocked: ' + str(exc)[:50]))
                continue
            best, rej = self._plan_variants(T, options, path[-1].copy(), kw, 'regrasp', **({'default_only': True} if only else {}))
            if best is None:
                tried.append((fraction, no_grasp_reason(rej)))
                continue
            self.script = self._executor(q, [('regrasp re-centre', STANCE_S, *ramp),
                                             ('regrasp re-centre settle', STANCE_SETTLE_S, ramp[0][-1:], ramp[1][-1:])])
            self.nom = path[-1].copy()
            self.steps = getattr(self, 'steps', 0) + 1     # counted as a move within MAX_STEPS
            self.state = 'recentre'
            if not again:
                self.recentre_base = (q[:2] + shift).copy()    # the first move's full (1.0) goal, for recentre_again
            self._record(event='support re-centre', fraction=fraction, shift_xy=(goal[:2] - q[:2]).round(4).tolist(),
                         predicted_variant=best[1], predicted_clearance_mm=_finite(best[2], 1000., 1), tried=tried,
                         **({'again': True} if again else {}))
            return True
        self._record(event='support re-centre', fraction=None, tried=tried, **({'again': True} if again else {}))
        return False

    def _step_again(self, joints):
        """After a refused stroke-2 plan from the measured stance (no re-centring): one more SONIC step back toward
        the target range, then a new range fit, stance, image and plan; within MAX_STEPS. True when started."""
        from .locomotion import FORWARD_LEAD
        short = self.target_range - float(-self.nom[0])
        if STANCE_RECENTRE or self.steps >= MAX_STEPS or short <= RANGE_TOL_M:
            return False
        self._record(event='step again', short_m=round(short, 4), steps=self.steps)
        self.state = 'step back'
        self._begin_loco(joints, again=short + FORWARD_LEAD)   # SONIC stops FORWARD_LEAD before the request
        return True

    def _plan_clear(self, T, options, q, kw):
        """Planner calls on the ranked options; a candidate that fails the part clearance is dropped and the planner
        runs again on the rest. Returns (pick or None, rejections, clearance of the returned plan)."""
        pitch = ('stroke 2' if kw.get('insert_pull_m') is not None else 'regrasp') in KEEP_STANCE_PITCH
        rejected = []
        for _ in range(PART_TRIES):
            if _count_pick(self):
                rejected.append({'id': None, 'reason': 'planning budget exceeded (%s)' % _over_plan_budget(self)})
                break
            pick = self._pick(self.root, self.slot, T, options, start=q, index_clear=self.index_clear, keep_left_arm=True,
                        keep_base=True, keep_torso_pitch=pitch, **kw)
            rejected += pick.rejected
            c = pick.candidate
            if c is None:
                break
            dist, where = self.clearance.margin(pick, T, stop_below=PART_CLEAR_M)
            self._dump_mark(pick, dist)
            if dist >= PART_CLEAR_M:
                hand, at = self.clearance.hand_margin(pick, T)
                depth = self.clearance.pregrasp_depth(pick, T)
                if depth < -PREGRASP_GRAZE_M:
                    dist, where = None, None
                    rejected.append({'id': c['id'], 'reason': 'pre-grasp hand %.1f mm inside the part' % (-1000 * depth)})
                elif hand < HAND_CLEAR_M:
                    # Re-plan this candidate with a straight pre-grasp entry; keep the entry with the largest hand
                    # clearance that also keeps the robot clearance.
                    best = None
                    for u in ENTRY_DIRS:
                        if _count_pick(self):
                            break
                        try:
                            alt = self._pick(self.root, self.slot, T, [c], start=q, index_clear=self.index_clear,
                                       keep_left_arm=True, keep_base=True, keep_torso_pitch=pitch,
                                       entry_offset_m=ENTRY_M * np.asarray(u), **kw)
                        except (Unreachable, ValueError):
                            continue
                        if alt.candidate is None:
                            continue
                        h2, at2 = self.clearance.hand_margin(alt, T)
                        if h2 < HAND_CLEAR_M or (best is not None and h2 <= best[1]):
                            continue
                        d2, w2 = self.clearance.margin(alt, T, stop_below=PART_CLEAR_M)
                        self._dump_mark(alt, d2)
                        if d2 >= PART_CLEAR_M:
                            best = (alt, h2, d2, w2)
                    if best is None:
                        dist, where = None, None
                        rejected.append({'id': c['id'],
                                         'reason': 'hand-part clearance %.1f mm: %s' % (1000 * hand, at)})
                    else:
                        pick, _, dist, where = best
            if dist is not None and dist >= PART_CLEAR_M and kw.get('body_clear') is not None:
                # The sideways move is new: the attached part must also keep clear of the rack boxes it was not
                # already touching at the estimate (the planner model has no part body).
                rack, box = self.clearance.rack_margin(pick, T)
                if rack < RACK_CLEAR_M:
                    dist, where = None, None
                    rejected.append({'id': c['id'], 'reason': 'part-rack clearance %.1f mm: %s' % (1000 * rack, box)})
            if dist is not None and dist >= PART_CLEAR_M:
                return pick, rejected, dist
            if dist is None:
                gone = {c['id']} | {r.get('id') for r in pick.rejected}
                options = [o for o in options if o['id'] not in gone]
                if not options:
                    break
                continue
            rejected.append({'id': c['id'], 'reason': 'part clearance %.1f mm: %s' % (1000 * dist, where)})
            # Drop this candidate and every one the planner already refused, so each re-plan is new work.
            gone = {c['id']} | {r.get('id') for r in pick.rejected}
            options = [o for o in options if o['id'] not in gone]
            if not options:
                break
        return None, rejected, None

    def _body_clear_variants(self, T, q):
        """Body-clearing regrasp settings from the estimate and the public slot layout (no simulator state)."""
        if self.clearance.part is None:
            self.clearance.part = PartSDF(self.clearance.visual)
        T = np.asarray(T, float)
        P = self.clearance.part.V @ T[:3, :3].T + T[:3, 3]
        side = float(np.sign(P[:, 1].mean() - q[1])) or 1.     # part side of the pelvis in world y
        slot = _layout(Path(self.root))[1][self.slot]
        inside = P[P[:, 0] > slot['pos'][0]]
        if not len(inside):
            return []
        half = slot['size'][1] / 2.
        room = (inside[:, 1].min() - (slot['pos'][1] - half) if side < 0
                else slot['pos'][1] + half - inside[:, 1].max())
        lat = float(np.clip(room - SLOT_SIDE_MARGIN_M, 0., BODY_CLEAR_LAT_MAX))
        # The planner's regrasp waist pitch: the stance pitch (KEEP_STANCE_PITCH) or the dock pitch.
        pitch = float(q[21] if 'regrasp' in KEEP_STANCE_PITCH else dock_qpos(self.root, self.slot)[21])
        out = []
        for mag in BODY_CLEAR_YAW:
            yaw = side * mag
            out.append(dict(torso=[yaw, 0., pitch], exit_torso=[yaw + side * BODY_CLEAR_EXIT_YAW, 0., pitch],
                            lat_m=side * lat, lat_frac=BODY_CLEAR_LAT_FRAC))
        return out

    def _stop(self, reason):
        self.fail = reason
        self.info['reason'] = reason
        self._record(event='stop', reason=reason)
        self.state = 'stopped'

    # ---- tick ---------------------------------------------------------------
    def tick(self, obs):
        if self.state == 'stroke 1':
            cmd, phase, effort, reason, packet = super().tick(obs)
            if self.pick is None or not self.pick.done:
                return cmd, phase, effort, reason, packet
            if self.pick.reason != 'visual lift confirmation required':
                self._stop('stroke 1: ' + self.pick.reason)
                return cmd, phase, effort, self.fail, self.info
            self.state = 'release 1'
            self._record(event='stroke end', candidate=self.pick.candidate['id'], board_rank=self.info.get('board_rank'))
            self._begin_release(obs.joints)
            return cmd, self.state, effort, self.fail, self.info
        if obs.t < self.t or obs.t - self.t > .01:
            raise ValueError('Invalid observation or sensor clock')
        if obs.t > self.t:
            mj.mju_quatIntegrate(self.imu, obs.gyro, obs.t - self.t)
        self.t = obs.t
        self.ms = int(round(obs.t * 1000))
        self.gyro_buf = (self.gyro_buf + [np.asarray(obs.gyro, float)])[-20:]
        self.accel_buf = (self.accel_buf + [np.asarray(obs.accel, float)])[-20:]
        if self.state == 'stopped':
            # The engine stops at the first non-empty reason; this branch only keeps the hold stable.
            ex = self.script or self.pick or self.hold
            return ex.step(obs.joints, obs.rates, self.imu, .001, obs.tactile), 'stopped', 0., self.fail, self.info
        if self.state.startswith('release'):
            cmd = self.script.step(obs.joints, obs.rates, self.imu, .001, obs.tactile)
            phase = self.state + ' | ' + self.script.phase
            if not self.script.done:
                return cmd, phase, 0., '', None
            if self.script.index < len(self.script.path):
                self._stop('release interrupted: ' + self.script.reason)
                return cmd, phase, 0., self.fail, self.info
            if self.state == 'release 1':
                self.state = 'step back'
                self._begin_loco(obs.joints)
                return cmd, phase, 0., self.fail, dict(self.info, want_depth=True)
            if self.diag == 'recentre':
                self._begin_recentre(obs.joints)
                return cmd, phase, 0., self.fail, self.info
            self.state = 'observe 3'
            self._record(event='recapture request')
            return cmd, phase, 0., '', dict(self.info, recapture_request=True)
        if self.state == 'recentre':
            cmd = self.script.step(obs.joints, obs.rates, self.imu, .001, obs.tactile)
            if not self.script.done:
                return cmd, 'regrasp re-centre', 0., '', None
            if self.script.index < len(self.script.path):
                self._stop('regrasp re-centre interrupted: ' + self.script.reason)
                return cmd, 'regrasp re-centre', 0., self.fail, self.info
            self.state = 'observe 3'
            self._record(event='recapture request')
            return cmd, 'regrasp re-centre', 0., '', dict(self.info, recapture_request=True)
        if self.state == 'step back':
            cmd = self._loco_step(obs)
            if self.state == 'step back':
                return cmd, 'step back | SONIC ' + (self.loco_act[0] if self.loco_act else 'idle'), 0., '', None
            if self.state == 'stopped':
                return cmd, 'step back', 0., self.fail, dict(self.info, want_depth=False)
            return cmd, 'stance transition', 0., '', dict(self.info, want_depth=False)
        if self.state == 'stance':
            cmd = self.script.step(obs.joints, obs.rates, self.imu, .001, obs.tactile)
            if not self.script.done:
                return cmd, 'stance transition', 0., '', None
            if self.script.index < len(self.script.path):
                self._stop('stance interrupted: ' + self.script.reason)
                return cmd, 'stance transition', 0., self.fail, self.info
            self.state = 'observe 2'
            self._record(event='recapture request')
            return cmd, 'stance transition', 0., '', dict(self.info, recapture_request=True)
        if self.state in ('end look', 'end return'):
            cmd = self.script.step(obs.joints, obs.rates, self.imu, .001, obs.tactile)
            phase = 'front-end look' + (' return' if self.state == 'end return' else '')
            if not self.script.done:
                return cmd, phase, 0., '', None
            if self.script.index < len(self.script.path):
                self._stop(phase + ' interrupted: ' + self.script.reason)
                return cmd, phase, 0., self.fail, self.info
            if self.state == 'end look':
                self.state = 'end image'
                self._record(event='recapture request')
                return cmd, phase, 0., '', dict(self.info, recapture_request=True)
            if self._end_return(obs):
                return cmd, phase, 0., '', dict(self.info, recapture_request=True)
            return cmd, phase, 0., self.fail, self.info
        if self.state == 'end image':
            cmd = self.script.step(obs.joints, obs.rates, self.imu, .001, obs.tactile)
            if obs.rgb is not None and obs.depth is not None:
                self._end_image(obs)
                return cmd, 'register near end', 0., self.fail, self.info
            return cmd, 'wait for head image', 0., '', None
        if self.state in ('observe 2', 'observe 3'):
            cmd = self.script.step(obs.joints, obs.rates, self.imu, .001, obs.tactile)
            if obs.rgb is not None and obs.depth is not None:
                self._observe_pulled(obs)
                if self.state == 'step back':
                    return cmd, 'register pulled part', 0., '', dict(self.info, want_depth=True)
                if self._relook and not self.fail:
                    self._relook = False
                    return cmd, 'register pulled part (re-look)', 0., '', dict(self.info, recapture_request=True)
                return cmd, 'register pulled part', 0., self.fail, self.info
            return cmd, 'wait for head image', 0., '', None
        if self.state in ('stroke 2', 'regrasp'):
            if self.state == 'regrasp' and self.pick.done and obs.rgb is not None and obs.depth is not None:
                # Terminal frame from the engine after the hold: the same bounded exit check as the docked policy.
                self.verify_exit(obs)
                return np.zeros(43), 'Check extraction', float(self.pick.grip_effort), self.info['reason'], self.info
            cmd = self.pick.step(obs.joints, obs.rates, self.imu, .001, obs.tactile)
            effort = float(self.pick.grip_effort)
            if not self.pick.done:
                return cmd, self.pick.phase, effort, '', None
            if self.state == 'regrasp':
                self._record(event='regrasp end', reason=self.pick.reason)
                self.info['reason'] = self.pick.reason
                return cmd, self.pick.phase, effort, self.pick.reason, self.info
            if self.pick.reason != 'visual lift confirmation required':
                self._stop('stroke 2: ' + self.pick.reason)
                return cmd, self.pick.phase, effort, self.fail, self.info
            self._record(event='stroke end', candidate=self.pick.candidate['id'])
            self.state = 'release 2'
            self._begin_release(obs.joints)
            return cmd, self.state, effort, self.fail, self.info
        raise RuntimeError('unknown state ' + self.state)
