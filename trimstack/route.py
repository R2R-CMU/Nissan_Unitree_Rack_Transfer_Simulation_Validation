"""Precomputed placement route (DEVELOPMENT, default off: TRIM_PLACE_ROUTE=1 selects it; nothing reads it unless set).

A route is a list of waypoints in the RACK frame, not in the robot frame: each waypoint is the wrist pose (position and
rotation of the hand frame) that the in-hand part must reach for the opening. The rack does not move with the robot, so
the wrist targets are the same for every base estimate. A base error does not move the targets; it changes the robot's
kinematics, so each waypoint is solved again from the measured base pose (IK at that base). Only the joint seeds move.

Adaptation to a measured base and in-hand pose:
  - base:    the pelvis pose (x, y, z, quat) estimated at the dock; used as the root of the IK model.
  - in-hand: T_wrist_part (part pose in the wrist frame) from the grasp estimate; maps the rack-frame part pose to the
             wrist target: wrist = part_pose * inv(T_wrist_part).
Solving is the planner's own IK (motion._Arm.solve); refusals carry the solver's reason (wrist IK, joint limits).

File format (JSON):
  {"format": "trimstack.route/1", "frame": "rack", "slot": "D01", "part_id": "part1", "source": "<study folder>",
   "waist": [yaw, roll, pitch], "waypoints": [
      {"name": "entry", "phase": "placement", "seconds": 2.0,
       "part_xyz": [x, y, z], "part_R": [[...3x3...]], "seeds": [7 arm values, optional]} ...]}
Part poses are in the RACK frame (the part origin and rotation as the opening expects). Waypoint times are the speed.
"""
import json
import math

import numpy as np

FORMAT = 'trimstack.route/1'
MAX_SECONDS = 20.0


class RouteError(ValueError):
    pass


def _finite(v, what):
    a = np.asarray(v, float)
    if not np.all(np.isfinite(a)):
        raise RouteError('%s is not finite' % what)
    return a


def load(obj):
    """Validate a route (dict or JSON text). Returns a dict with numpy arrays in the waypoints."""
    if isinstance(obj, str):
        obj = json.loads(obj)
    if obj.get('format') != FORMAT:
        raise RouteError('format must be %s' % FORMAT)
    if obj.get('frame') != 'rack':
        raise RouteError('route waypoints must be in the rack frame')
    wps = obj.get('waypoints') or []
    if not wps:
        raise RouteError('route has no waypoints')
    out = []
    for w in wps:
        name = str(w.get('name', ''))
        secs = float(w.get('seconds', 0.0))
        if not (0.0 < secs <= MAX_SECONDS) or not math.isfinite(secs):
            raise RouteError('waypoint %s: seconds must be in (0, %g]' % (name, MAX_SECONDS))
        xyz = _finite(w['part_xyz'], 'part_xyz of %s' % name)
        R = _finite(w['part_R'], 'part_R of %s' % name)
        if xyz.shape != (3,) or R.shape != (3, 3):
            raise RouteError('waypoint %s: part_xyz must be 3 values and part_R 3x3' % name)
        if not np.allclose(R @ R.T, np.eye(3), atol=1e-6) or np.linalg.det(R) < 0:
            raise RouteError('waypoint %s: part_R is not a rotation' % name)
        seeds = None if w.get('seeds') is None else _finite(w['seeds'], 'seeds of %s' % name)
        out.append(dict(name=name, phase=str(w.get('phase', '')), seconds=secs, part_xyz=xyz, part_R=R, seeds=seeds))
    return dict(format=FORMAT, slot=str(obj.get('slot', '')), part_id=str(obj.get('part_id', '')),
                source=str(obj.get('source', '')), waist=obj.get('waist'), waypoints=out)


def wrist_target(part_xyz, part_R, T_wrist_part):
    """Rack-frame part pose -> rack-frame wrist pose, through the in-hand transform (part pose in the wrist frame)."""
    T = np.asarray(T_wrist_part, float)
    Rw_part, pw_part = T[:3, :3], T[:3, 3]
    # part = wrist * T_wrist_part  =>  wrist = part * inv(T_wrist_part)
    Rw = part_R @ Rw_part.T
    pw = part_xyz - Rw @ pw_part
    return pw, Rw


def solve(arm, route, T_wrist_part, q_start):
    """Solve every waypoint at the measured base. arm: a planner's _Arm (motion._Arm) built at this base.
    Returns (list of joint vectors, None) or (partial list, refusal reason). No dense clearance here (see check_dense)."""
    q_prev = np.asarray(q_start, float).copy()
    out = []
    for w in route['waypoints']:
        pw, Rw = wrist_target(w['part_xyz'], w['part_R'], T_wrist_part)
        seed = q_prev.copy()
        if w['seeds'] is not None:
            seed[36:43] = w['seeds']
        try:
            q = arm.solve(seed, pw, Rw)
        except Exception as exc:          # the solver's reason is kept as the refusal
            return out, '%s: %s' % (w['name'], exc)
        out.append(dict(name=w['name'], q=np.asarray(q, float), seconds=w['seconds'], phase=w['phase']))
        q_prev = np.asarray(q, float)
    return out, None


def check_dense(segments, clearance_fn, rule_mm=5.0, step=0.05):
    """Dense clearance check between consecutive waypoints: clearance_fn(q) -> minimum distance (mm). Refuses below rule_mm.
    The planner's own checker is passed in (no new geometry here)."""
    for a, b in zip(segments[:-1], segments[1:]):
        n = max(2, int(math.ceil(max(1e-9, float(np.abs(b['q'] - a['q']).max())) / step)))
        for i in range(n + 1):
            f = i / n
            q = (1 - f) * a['q'] + f * b['q']
            c = clearance_fn(q)
            if c < rule_mm:
                return '%s -> %s: clearance %.1f mm below %.1f mm' % (a['name'], b['name'], c, rule_mm)
    return None
