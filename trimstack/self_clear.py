"""Hidden robot-robot self-collision check (development, read only).

The contact filter of the approved model (contype/conaffinity bits) makes some robot-robot geom pairs
inactive, so MuJoCo never reports their penetration. This module lists those pairs from the model and
measures their signed distance at a joint configuration. Inputs are the model and a qpos vector only
(no truth, no simulator state). The caller's MjData is never touched: a private scratch MjData per model is used.
It changes no command and is not called by any controller.

Definitions
  robot geom   : a collision geom (contype or conaffinity non-zero) whose body name starts with a robot
                 prefix (left_, right_, waist, pelvis, torso, head, imu).
  active pair  : (contype_a & conaffinity_b) or (contype_b & conaffinity_a) is non-zero.
  neighbour    : same body or parent-child (one tree step). Siblings are NOT neighbours.
  two-step     : grandparent/grandchild. Neighbour only when the two geoms overlap in the zero posture (qpos0);
                 such exceptions are returned by hidden_pairs(m, exceptions=[...]).
  hidden pair  : robot geom pair, not active, not a neighbour.
Usage
  from trimstack.self_clear import load_model, hidden_pairs, clearance, violations
  m = load_model()                                  # default: $TRIM_ROOT/g1_free.xml (TRIM_ROOT or ~/nissan_workcell_2026-12-13)
  pairs = hidden_pairs(m)
  dist_m, pair = clearance(m, qpos, pairs)          # smallest signed distance in metres (negative = overlap)
  bad = violations(m, qpos, pairs, margin=0.0)      # sorted [(distance_m, (geom_a, geom_b), (body_a, body_b)), ...] below margin
"""
import os
import threading
from pathlib import Path

import mujoco
import numpy as np

ROBOT_PREFIXES = ('left_', 'right_', 'waist', 'pelvis', 'torso', 'head', 'imu')
DEFAULT_CUTOFF = 0.03
_SCRATCH = threading.local()


def load_model(path=None):
    root = Path(os.environ.get('TRIM_ROOT', str(Path.home() / 'nissan_workcell_2026-12-13')))
    return mujoco.MjModel.from_xml_path(str(path or (root / 'g1_free.xml')))


def _body(m, g):
    return m.body(m.geom_bodyid[g]).name


def _parent(m, body_name):
    return m.body(m.body_parentid[m.body(body_name).id]).name


def robot_geoms(m):
    """Collision geoms of robot bodies."""
    return [g for g in range(m.ngeom)
            if (m.geom_contype[g] or m.geom_conaffinity[g]) and _body(m, g).startswith(ROBOT_PREFIXES)]


def active(m, a, b):
    """True when the contact filter lets geoms a and b collide."""
    return bool((m.geom_contype[a] & m.geom_conaffinity[b]) or (m.geom_contype[b] & m.geom_conaffinity[a]))


def tree_steps(m, ba, bb):
    """Parent steps between two bodies: 0 same body, 1 parent-child, 2 grandparent/grandchild; None otherwise."""
    if ba == bb:
        return 0
    if _parent(m, ba) == bb or _parent(m, bb) == ba:
        return 1
    if _parent(m, _parent(m, ba)) == bb or _parent(m, _parent(m, bb)) == ba:
        return 2
    return None


def is_neighbour(m, ba, bb):
    """Same body or parent-child (one step). Two-step pairs are handled in hidden_pairs."""
    return tree_steps(m, ba, bb) in (0, 1)


def hidden_pairs(m, exceptions=None):
    """Robot geom pairs that the filter never checks and that are not kinematic neighbours.

    Two-step pairs overlapping in the zero posture are excluded and, when a list is passed, appended to
    `exceptions` as (body_a, body_b, distance_m). Returns (geom_a, geom_b) ids, sorted, no duplicates."""
    rg = robot_geoms(m)
    d0 = mujoco.MjData(m)
    mujoco.mj_forward(m, d0)
    out = []
    for i, a in enumerate(rg):
        for b in rg[i + 1:]:
            if active(m, a, b):
                continue
            steps = tree_steps(m, _body(m, a), _body(m, b))
            if steps in (0, 1):
                continue
            if steps == 2:
                dist0 = mujoco.mj_geomDistance(m, d0, a, b, DEFAULT_CUTOFF, None)
                if dist0 < 0.0:
                    if exceptions is not None:
                        exceptions.append((_body(m, a), _body(m, b), float(dist0)))
                    continue
            out.append((a, b))
    return out


def pair_names(m, pairs):
    return [(_body(m, a), m.geom(a).name or str(a), _body(m, b), m.geom(b).name or str(b)) for a, b in pairs]


def _scratch(m, qpos):
    """Thread-local private MjData for the model in use; qpos must be a finite vector of length nq."""
    q = np.asarray(qpos, dtype=float)
    if q.shape != (m.nq,):
        raise ValueError('qpos must have shape (%d,), got %s' % (m.nq, q.shape))
    if not np.all(np.isfinite(q)):
        raise ValueError('qpos contains non-finite values')
    cache = getattr(_SCRATCH, 'entry', None)
    if cache is None or cache[0] is not m:
        cache = (m, mujoco.MjData(m))   # keeps only the most recent model
        _SCRATCH.entry = cache
    d = cache[1]
    d.qpos[:] = q
    mujoco.mj_kinematics(m, d)
    return d


def _check_limits(cutoff, margin=None):
    if not np.isfinite(cutoff) or cutoff <= 0:
        raise ValueError('cutoff must be a finite positive number')
    if margin is not None:
        if not np.isfinite(margin):
            raise ValueError('margin must be finite')
        if margin > cutoff:
            raise ValueError('margin must not exceed cutoff')


def _distances(m, qpos, pairs, cutoff):
    """Yield (distance_m, (geom_a, geom_b)) for pairs closer than cutoff (mj_geomDistance caps far pairs at cutoff)."""
    _check_limits(cutoff)
    d = _scratch(m, qpos)
    for a, b in pairs:
        c = np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b]
        if c > cutoff:
            continue
        s = mujoco.mj_geomDistance(m, d, a, b, cutoff, None)
        if s < cutoff:
            yield float(s), (int(a), int(b))


def clearance(m, qpos, pairs, cutoff=DEFAULT_CUTOFF):
    """Smallest signed distance (m) over the pairs at qpos, and its geom pair.

    Returns (None, None) when no pair is nearer than cutoff."""
    best = None
    for s, p in _distances(m, qpos, pairs, cutoff):
        if best is None or s < best[0]:
            best = (s, p)
    return (None, None) if best is None else best


def violations(m, qpos, pairs, margin=0.0, cutoff=DEFAULT_CUTOFF):
    """Pairs whose signed distance at qpos is below margin (m): sorted list of (distance_m, (geom_a, geom_b), (body_a, body_b))."""
    if margin is None:
        raise ValueError('margin must be a number')
    _check_limits(cutoff, margin)
    out = []
    for s, (a, b) in _distances(m, qpos, pairs, cutoff):
        if s < margin:
            out.append((s, (a, b), (_body(m, a), _body(m, b))))
    return sorted(out)
