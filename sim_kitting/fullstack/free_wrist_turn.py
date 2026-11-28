"""Find a free-space wrist orientation when fixed-position IK saturates during a payload turn."""

import mujoco
import numpy as np


def rotation_error(target, actual):
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, (target @ actual.T).ravel())
    if quat[0] < 0:
        quat *= -1
    velocity = np.empty(3)
    mujoco.mju_quat2Vel(velocity, quat, 1.0)
    return velocity


def orientation_first(job, desired):
    """Use seven physical joints, with soft position limits inside the right-side carry space."""
    model, data, work = job.model, job.data, job.kin
    work.qpos[:] = data.qpos
    pelvis = data.body("pelvis")
    rotation = pelvis.xmat.reshape(3, 3)
    anchor = np.array([0.24, -0.22, 0.23])
    lower = np.array([0.105, -0.38, 0.10])
    upper = np.array([0.35, -0.12, 0.36])
    jpos, jrot = np.empty((3, model.nv)), np.empty((3, model.nv))
    identity = np.eye(7)
    qmin, qmax = job.limits[:, 0] + 0.012, job.limits[:, 1] - 0.012
    previous = job.turn_j1.copy()

    def sample(q):
        work.qpos[job.arm_q] = q
        mujoco.mj_kinematics(model, work)
        local = rotation.T @ (work.site_xpos[job.tool_id] - pelvis.xpos)
        omega = rotation_error(desired, work.site_xmat[job.tool_id].reshape(3, 3))
        return local, omega

    def cost(q):
        local, omega = sample(q)
        outside = np.clip(local, lower, upper) - local
        clear = 0.03
        for frac in (0.25, 0.5, 0.75, 1.0):
            work.qpos[job.arm_q] = (1 - frac) * job.turn_j0 + frac * q
            mujoco.mj_kinematics(model, work)
            pair = job.clear_pairs
            delta = work.geom_xpos[pair[:, 0]] - work.geom_xpos[pair[:, 1]]
            nearby = np.linalg.norm(delta, axis=1) < job.clear_radius + 0.028
            for a, b in pair[nearby]:
                clear = min(
                    clear, mujoco.mj_geomDistance(model, work, a, b, 0.028, None)
                )
        score = (
            np.linalg.norm(omega)
            + 12 * np.linalg.norm(outside)
            + 0.16 * np.linalg.norm(anchor - local)
            + 0.015 * np.linalg.norm(q - job.turn_j0)
            + 16 * max(0.0, 0.018 - clear)
        )
        return score, np.linalg.norm(omega), clear

    best_score, old_angle, best_clear = cost(previous)
    if old_angle < np.deg2rad(9.0):
        return
    best, best_angle = previous, old_angle
    for seed in (
        previous,
        job.turn_j0,
        job.stowed_arm,
        job.arm_neutral,
        (qmin + qmax) / 2,
    ):
        q = np.clip(seed.copy(), qmin, qmax)
        for _ in range(60):
            local, omega = sample(q)
            outside = np.clip(local, lower, upper) - local
            if np.linalg.norm(omega) < 0.022 and np.linalg.norm(outside) < 0.008:
                break
            mujoco.mj_comPos(model, work)
            mujoco.mj_jacSite(model, work, jpos, jrot, job.tool_id)
            weight = np.where(abs(outside) > 0.002, 3.0, 0.35)
            jac = np.vstack(
                [
                    jrot[:, job.arm_d],
                    weight[:, None] * (rotation.T @ jpos[:, job.arm_d]),
                ]
            )
            residual = np.r_[omega, weight * (outside + 0.12 * (anchor - local))]
            dq = np.linalg.solve(jac.T @ jac + 0.008 * identity, jac.T @ residual)
            q = np.clip(q + np.clip(dq, -0.16, 0.16), qmin, qmax)
        score, angle, clearance = cost(q)
        if (
            score < best_score
            and angle < best_angle
            and clearance >= min(0.002, best_clear)
        ):
            best, best_score, best_angle, best_clear = q, score, angle, clearance
    if best_angle < old_angle - 0.04:
        job.turn_j1 = best.copy()
        job.events.append(
            {
                "t": round(float(data.time), 3),
                "event": "free_space_wrist_reach",
                "original_predicted_error_deg": round(float(np.rad2deg(old_angle)), 2),
                "revised_predicted_error_deg": round(float(np.rad2deg(best_angle)), 2),
                "minimum_sampled_link_clearance_m": round(float(best_clear), 4),
            }
        )


def enable_free_wrist_turn(job):
    """Retain the standard fixed-position plan wherever it reaches the sensed pose."""
    from .physics import rz

    original = job._plan_payload_turn

    def plan():
        original()
        if job.part_type == "upper_hatch_finisher":
            orientation_first(job, rz(-job.map_yaw) @ job.turn_end)

    job._plan_payload_turn = plan
