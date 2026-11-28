"""Release with a reverse stance target when encoder tracking and forward drift rise."""

import numpy as np
from sim_kitting.fullstack.physics import smooth


def install(job, backoff=0.073):
    nav = job.nav.command
    leg = job._leg
    # AisleSonic replaces _leg at construction. Applying this before that is
    # intentional: the docking leg controller consumes the corrected twist.
    trigger = None
    trigger_at = []

    def navigate(station, slot=0, goal_offset_x=0.0):
        nonlocal trigger
        if station == "target" and job.phase in ("open", "withdraw"):
            now = float(job.data.time)
            wrist = job._in_map(job.data.site_xpos[job.tool_id])
            miss = float(np.linalg.norm(wrist - job.target_hand))
            v = float(job.filtered_v[0])
            if trigger is None and (miss > 0.026 or v > 0.055):
                trigger = now
                trigger_at.append(
                    {
                        "time": round(now, 3),
                        "event": "back_out_on_tracking_error",
                        "wrist_error_m": round(miss, 4),
                        "estimated_forward_velocity_mps": round(v, 3),
                    }
                )
                job.velocity_integral[0] = min(0.0, job.velocity_integral[0])
            if trigger is not None:
                amount = smooth(min(1.0, (now - trigger) / 0.50))
                goal_offset_x -= backoff * amount
                job.velocity_integral[0] = min(0.0, job.velocity_integral[0])
        return nav(station, slot, goal_offset_x)

    job.nav.command = navigate
    job.reobserve_log = trigger_at


def install_velocity_guard(job, speed=0.12):
    nav = job.nav.command
    triggered = None
    log = []
    job.reobserve_log = log

    def navigate(station, slot=0, goal_offset_x=0.0):
        nonlocal triggered
        output = nav(station, slot, goal_offset_x)
        if station != "target" or job.phase not in ("lower", "open", "withdraw"):
            return output
        now = float(job.data.time)
        wrist = job._in_map(job.data.site_xpos[job.tool_id])
        error = float(np.linalg.norm(wrist - job.target_hand))
        x = float(job.nav.control_pose[0])
        v = float(job.filtered_v[0])
        if triggered is None and (error > 0.024 or x + 0.22 * v > 0.030):
            triggered = now
            log.append(
                {
                    "time": round(now, 3),
                    "phase": job.phase,
                    "event": "reduce_measured_forward_sway",
                    "encoder_error_m": round(error, 4),
                    "predicted_stance_x_m": round(x + 0.22 * v, 4),
                }
            )
        if triggered is not None:
            from sim_kitting.fullstack.physics import rz

            body_rack = rz(-float(job.nav.control_pose[2]))[:2, :2]
            ramp = smooth(np.clip((now - triggered) / 0.34, 0, 1))
            # Preserve measured lateral/yaw control while backing away at a
            # bounded speed; the normal withdrawal can still ask to move faster.
            forward = (body_rack.T @ output[:2])[0]
            retreat = -speed * ramp if x > -0.035 else 0.0
            output[:2] += body_rack @ np.array([min(0.0, retreat - forward), 0.0])
            job.velocity_integral[0] = min(0.0, job.velocity_integral[0])
        return output

    job.nav.command = navigate


def install_centered_exit(job, lateral):
    original = job._move_hand

    def move_hand(target, duration):
        if job.phase == "open":
            # The mapped positive wall is next to the index finger. Keep the
            # fingers level until they open, then back out toward the roomier side.
            s = smooth(np.clip((job.stage_age - 0.27) / 0.63, 0, 1))
            return job.hand_start + s * np.array([-0.025, -lateral, 0.007])
        if job.phase == "withdraw":
            frac = smooth(np.clip(job.stage_age / 1.1, 0, 1))
            first = job.hand_start + frac * np.array([-0.135, -0.006, 0.005])
            after = smooth(np.clip((job.stage_age - 1.1) / 1.45, 0, 1))
            return (1 - after) * first + after * (job.place + [-0.29, -0.015, 0.065])
        return original(target, duration)

    job._move_hand = move_hand
