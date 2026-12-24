"""Caller rules (wrist-fit agent, commit 9c83284fc, WaitingPointJob): last must be the accepted T_wrist_part of THIS carry; a pose
from another walk is not detected inside the job. One new job per picture; a None at the slot end is no estimate and is not polled again.
Run B wrist estimate at the picture: picture -> W for connection.picture() and picture_stop(). Interface and fake-estimator test;
no engine change, no live use.

Contract (what the connection needs):
  picture_estimate(job, depth, joints, last, age_s, t_picture) -> (t_now, W) or raises WristRefusal(rule); job: one new job per picture
    - the job is started at the picture time t_picture and must answer within the flow's wrist slot (the run's record, RC.RUN_SLOTS)
      (the fixed slot, in ticks; 0.5 s now, 1.0 s if the rack fit is released: then the constant changes, one place, in run_b_flow).
    - t_now = t_picture + slot is the time to pass to connection.picture(t_now, W, base_shift, t_picture=t_picture).
    - an estimate that is not ready at the slot end is refused by name ('W not ready at the slot end'); there is no waiting past
      the slot (the flow would start its correction late).
    - an estimator refusal (ok False) is refused with its reason.
  The same function serves picture_stop() with the stop picture time.

Notes (superseded by WaitingPointJob, commit 9c83284fc on dev/wrist-fit): WalkEndJob is the walk-end (grip) check, budget 3.5 s, and the picture uses WaitingPointJob(fit, budget_s); the
walk-end budget. The picture path needs the rack-fit budget (1.0 s). This module does NOT change BUDGET_S; the caller must give an
estimator whose charged time fits the slot, otherwise every picture is refused by name (the test shows it).
"""
import hashlib
import os
import re

import numpy as np

from . import run_b_connection as RC
from . import run_b_flow as RBF


class WristRefusal(RBF.RuleRefusal):
    def __init__(self, rule):
        super().__init__(rule)
        self.rule = rule


SLOT_S = RC.RUN_SLOTS['W_ESTIMATE_TICKS'] / RBF.TICK_HZ     # the run's slot (1.0 s)


def picture_checksum(depth, joints):
    """sha256 over type, shape and content of the two arrays that a wrist fit gets."""
    h = hashlib.sha256()
    for x in (depth, joints):
        h.update(('%s %s ' % (x.dtype.str, x.shape)).encode()); h.update(np.ascontiguousarray(x).tobytes())
    return h.hexdigest()


class WristError(Exception):
    """The fit did not refuse the picture, it failed: an error of the program."""


def refusal(reason):
    """Exception for a refused fit. The background job of the fit turns an exception into a refusal 'walk_end failed: Type: text'; that is an error, no rule."""
    kind = WristError if re.match(r'(walk_end|waiting_point) failed: ', str(reason)) else WristRefusal
    return kind('W refused: %s' % (reason or 'no reason given'))


def keep_picture(shots, name, depth, joints, t_picture):
    """Copy of exactly what the fit is about to get, with its checksum. For the evaluation after the run; nothing in the run reads it, and it never raises."""
    try:
        shots.append(dict(picture=name, t_picture=float(t_picture), sha256=picture_checksum(depth, joints), depth=depth.copy(), joints=joints.copy()))
    except Exception as e:
        shots.append(dict(picture=name, t_picture=t_picture, error='not kept: %s: %s' % (type(e).__name__, e)))


def picture_estimate(job, depth, joints, last, age_s, t_picture, slot_s=SLOT_S, record=None):
    """Waiting-point estimate at the picture time (fit.waiting_point, job: WaitingPointJob from the wrist module). last: the accepted
    T_wrist_part of this carry. Returns (t_now, W) with t_now = t_picture + slot_s (the time to pass to the connection).
    A late, refused or missing estimate is a WristRefusal by name, a failed job a WristError (the flow retries once). record: optional list; one dict per call
    with the load on this workstation (1 min average), the computing time, the charged time and the outcome, for the registration."""
    if t_picture is None:
        if record is not None:
            record.append(dict(t_picture=None, outcome='missing picture time'))
        raise WristRefusal('picture time stamp missing')
    t = float(t_picture)
    t_now = t + float(slot_s)
    load = os.getloadavg()[0] if hasattr(os, 'getloadavg') else None
    info = dict(t_picture=t, slot_s=float(slot_s), load_1min=load, compute_s=None, charged_s=None, outcome=None)
    if record is not None:
        record.append(info)
    try:
        job.start(depth, joints, last, age_s, t)                   # job: one new WaitingPointJob per picture; start() returns None
        r = job.poll(t_now)
    except Exception as e:                                         # a job error is a refusal by name, never a crash of the flow
        info['outcome'] = 'job error'
        raise WristError('job error: %s: %s' % (type(e).__name__, e))
    if r is None:
        info['outcome'] = 'late'
        raise WristRefusal('W not ready at the slot end (%.3f s after the picture)' % float(slot_s))
    info['compute_s'] = r.get('compute_s'); info['charged_s'] = r.get('charged_s')
    if not r.get('ok'):
        info['outcome'] = 'refused'
        raise refusal(r.get('reason'))
    W = r.get('T_wrist_part')
    if W is None:
        info['outcome'] = 'missing'
        raise WristRefusal('W missing in the estimate')
    info['outcome'] = 'ok'
    return t_now, W
