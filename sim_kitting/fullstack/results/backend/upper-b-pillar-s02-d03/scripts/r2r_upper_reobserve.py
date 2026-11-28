"""Keep a measured hand-to-part pose over short gaps; move the load into view on long gaps."""

import numpy as np
from r2r_upper_mouth import MouthControl, rotation_error


class ReobservedMouth(MouthControl):
    def __init__(self, job):
        super().__init__(job)
        self.direct = self.eye.read
        self.eye.read = self.measure
        self.capture = -100.0
        self.last_real = -100.0
        self.last_pair = None
        self.stable = 0
        self.valid_joints = None
        self.hand_joints = job.model.jnt_qposadr[
            job.model.actuator_trnid[job.fing_a, 0]
        ]
        self.missing_since = None
        self.view_start = None
        self.view_count = 0
        self.view_target = None
        self.return_start = None
        self.last_approach = None
        self.direct_log = []
        job.reobserve_log = self.direct_log

    def measure(self, data, prior, family):
        t = float(data.time)
        q = data.qpos[self.hand_joints].copy()
        now = self.direct(data, prior, family)
        if now is not None:
            tr, R, cam, pixels = now
            if self.last_pair is not None:
                dr = np.linalg.norm(tr - self.last_pair[0])
                da = np.degrees(rotation_error(self.last_pair[1], R))
                self.stable = (
                    self.stable + 1
                    if dr < 0.005 and da < 7 and t - self.last_real < 0.90
                    else 1
                )
            else:
                self.stable = 1
            self.valid_joints = q.copy()
            self.last_pair = (tr.copy(), R.copy())
            self.last_real = t
            self.direct_log.append(
                {
                    "time": round(t, 3),
                    "event": "measured",
                    "camera": cam,
                    "pixels": pixels,
                    "consecutive": self.stable,
                }
            )
            return now
        if (
            self.valid_joints is not None
            and np.max(np.abs(q - self.valid_joints)) > 0.085
        ):
            self.stable = 0
        if self.stable >= 2 and t - self.last_real <= 0.64:
            self.direct_log.append(
                {
                    "time": round(t, 3),
                    "event": "propagated",
                    "age": round(t - self.last_real, 3),
                }
            )
            return *self.last_pair, "encoder propagation", 0
        return None

    def policy(self):
        j = self.job
        t = float(j.data.time)
        if j.phase in ("carry", "orient_payload") and t - self.capture > 0.14:
            b = self.basis()
            self.measure(j.data, b.T @ j.place_rotation, j.part_type)
            self.capture = t
        if j.phase in ("preinsert", "insert"):
            if t - self.last_real > 0.65:
                if self.missing_since is None:
                    self.missing_since = t
            else:
                self.missing_since = None
            if (
                self.view_start is None
                and self.view_count < 2
                and self.missing_since is not None
                and t - self.missing_since > 1.15
            ):
                # Move the grasped part below the head's downward-looking lens,
                # out of the opening and clear of the upper divider.
                self.view_start = t
                self.view_count += 1
                self.view_origin = j._in_map(j.data.site_xpos[j.tool_id]).copy()
                self.view_target = self.head_inspection_point()
                self.direct_log.append(
                    {
                        "time": round(t, 3),
                        "event": "retract_to_inspect",
                        "target": self.view_target.round(4).tolist(),
                    }
                )
            if self.view_start is not None:
                acquired = self.last_real > self.view_start + 0.7 and self.stable >= 2
                if (
                    acquired and t - self.view_start > 1.6
                ) or t - self.view_start > 3.1:
                    self.direct_log.append(
                        {
                            "time": round(t, 3),
                            "event": "return_from_inspection",
                            "real_fix": acquired,
                        }
                    )
                    self.return_start = t
                    self.return_origin = j._in_map(j.data.site_xpos[j.tool_id]).copy()
                    self.view_start = None
                    self.missing_since = t
        return super().policy()

    def head_inspection_point(self):
        j = self.job
        f = self.eye.fk
        w = self.eye.tcp
        cam = j.model.camera("g1_head_rgb").id
        wr = f.site_xmat[w].reshape(3, 3)
        wp = j._in_map(j.data.site_xpos[j.tool_id])
        B = self.basis()
        G = B @ wr.T @ f.cam_xmat[cam].reshape(3, 3)
        eye = wp + B @ wr.T @ (f.cam_xpos[cam] - f.site_xpos[w])
        p = eye + G @ np.array([0.01, 0.080, -0.37])
        # Bound travel inside the aisle and the right arm's inspection volume.
        p[0] = np.clip(p[0], -0.20, 0.045)
        p[1] = np.clip(p[1], j.dest[1] - 0.08, j.dest[1] + 0.08)
        p[2] = np.clip(p[2], j.dest[2] - 0.24, j.dest[2] - 0.11)
        return p

    def ik(self, point, rot, initial=None):
        j = self.job
        if j.phase in ("preinsert", "insert"):
            if self.view_start is not None:
                age = j.data.time - self.view_start
                fraction = np.clip(age / 1.25, 0, 1)
                fraction = fraction**2 * (3 - 2 * fraction)
                target = self.view_origin + fraction * (
                    self.view_target - self.view_origin
                )
                return self.orig_ik(j._in_native(target), rot, initial)
            if self.return_start is not None:
                fraction = np.clip((j.data.time - self.return_start) / 1.50, 0, 1)
                fraction = fraction**2 * (3 - 2 * fraction)
                point = j._in_native(
                    self.return_origin
                    + fraction * (j._in_map(point) - self.return_origin)
                )
                if fraction >= 1:
                    self.return_start = None
        return super().ik(point, rot, initial)

    def navigation(self, station, slot=0, goal_offset_x=0.0):
        if self.view_start is not None and self.job.phase in ("preinsert", "insert"):
            goal_offset_x = -0.295
        return super().navigation(station, slot, goal_offset_x)

    def goto(self, phase):
        j = self.job
        if phase in ("insert", "lower") and (
            self.view_start is not None or self.return_start is not None
        ):
            return
        if (
            phase == "open"
            and j.phase == "lower"
            and j.data.time - self.last_real > 0.24
        ):
            if j.stage_age > 3.5:
                j._handoff("upper_pocket_release_image_missing")
            return
        return super().goto(phase)
