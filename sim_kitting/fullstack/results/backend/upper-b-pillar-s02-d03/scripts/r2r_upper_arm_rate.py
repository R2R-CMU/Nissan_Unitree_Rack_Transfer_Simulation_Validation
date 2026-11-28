"""Bound loaded-arm motor targets when redundant IK changes branch."""

import numpy as np


def install(job, vmax=2.4, amax=16.0):
    policy = job._policy
    dt = 0.020
    last = None
    vprev = np.zeros(7)
    events = []
    job.arm_rate_events = events
    loaded = {"preinsert", "insert", "lower", "open", "withdraw"}

    def command():
        nonlocal last, vprev
        before = job.phase
        previous_command = job.targetq[job.arm_a].copy()
        policy()
        if before not in loaded and job.phase not in loaded:
            last = None
            vprev.fill(0.0)
            return
        if last is None:
            last = previous_command.copy()
            vprev = np.clip(job.data.qvel[job.arm_d].copy(), -vmax, vmax)
        raw = job.targetq[job.arm_a].copy()
        want = (raw - last) / dt
        vel = np.clip(np.clip(want, -vmax, vmax), vprev - amax * dt, vprev + amax * dt)
        predicted = last + dt * vel
        bounded = np.clip(predicted, job.limits[:, 0], job.limits[:, 1])
        if np.max(np.abs(want - vel)) > 0.45 and (
            not events or job.data.time - events[-1]["time"] >= 0.16
        ):
            events.append(
                {
                    "time": round(float(job.data.time), 3),
                    "phase": before,
                    "peak_requested_rad_s": round(float(np.abs(want).max()), 3),
                    "peak_sent_rad_s": round(float(np.abs(vel).max()), 3),
                }
            )
        job.targetq[job.arm_a] = bounded
        vprev = (bounded - last) / dt
        last = bounded

    job._policy = command
