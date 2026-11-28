"""Camera-and-encoder clearance gate for the assisted top-pocket experiment."""

import numpy as np
import mujoco
from sim_kitting.fullstack.head_camera import sensor_scene_options
from r2r_upper_fitter import MarkedPartFitter, rotation_error
from sim_kitting.fullstack.pocket_clearance import PocketClearance
from sim_kitting.fullstack.physics import rz


class MouthOptics:
    def __init__(self, model):
        self.model = model
        self.r = mujoco.Renderer(model, 360, 640)
        self.options = sensor_scene_options()
        self.reader = MarkedPartFitter()
        self.fk = mujoco.MjData(model)
        self.encoders = model.jnt_qposadr[
            np.isin(
                model.jnt_type,
                [mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE],
            )
        ]
        self.tcp = model.site("grasp_center").id
        self.prior = None

    def read(self, sensor_data, wrist_from_goal, family):
        f = self.fk
        f.qpos[self.encoders] = sensor_data.qpos[self.encoders]
        mujoco.mj_kinematics(self.model, f)
        mujoco.mj_camlight(self.model, f)
        wr = f.site_xmat[self.tcp].reshape(3, 3)
        wp = f.site_xpos[self.tcp]
        prior = wrist_from_goal if self.prior is None else self.prior
        for cam in ("grasp_face_depth", "g1_head_rgb"):
            c = self.model.camera(cam)
            self.r.update_scene(sensor_data, camera=cam, scene_option=self.options)
            rgb = self.r.render().copy()
            self.r.enable_depth_rendering()
            try:
                depth = self.r.render().copy()
            finally:
                self.r.disable_depth_rendering()
            measurement = self.reader.fit(
                rgb,
                depth,
                wr.T @ (f.cam_xpos[c.id] - wp),
                wr.T @ f.cam_xmat[c.id].reshape(3, 3),
                float(c.fovy[0]),
                np.zeros(3),
                family,
                prior,
                reacquire=True,
            )
            if measurement is not None:
                off, R = measurement
                self.prior = R
                return off, R, cam, int(self.reader.last_marker_pixels)
        return None


class MouthControl:
    def __init__(self, j):
        self.job = j
        self.eye = MouthOptics(j.model)
        self.guard = PocketClearance(j.model)
        self.first_time = None
        self.last_t = -10
        self.travel = 0.0
        self.enabled = False
        self.good = 0
        self.prev = None
        self.offset = None
        j.lens = self.eye.r
        self.orig_policy = j._policy
        self.orig_goto = j._goto
        self.orig_ik = j._ik
        self.orig_nav = j.nav.command
        j._policy = self.policy
        j._goto = self.goto
        j._ik = self.ik
        j.nav.command = self.navigation
        self.samples = []
        j.mouth_samples = self.samples

    def basis(self):
        j = self.job
        return rz(j.map_yaw) @ j.data.site_xmat[j.tool_id].reshape(3, 3)

    def policy(self):
        j = self.job
        t = float(j.data.time)
        if j.phase not in ("preinsert", "insert", "lower"):
            self.first_time = None
            self.enabled = False
            return self.orig_policy()
        if self.first_time is None:
            self.first_time = t
            self.good = 0
            self.travel = 0.0
            self.prev = None
            self.hold_width = 0.0
        if t - self.last_t >= 0.102:
            self.last_t = t
            B = self.basis()
            obs = self.eye.read(j.data, B.T @ j.place_rotation, j.part_type)
            row = {"time": round(t, 3), "phase": j.phase}
            if obs is None:
                self.good = 0
                self.enabled = False
                row["camera"] = None
            else:
                off, R, name, n = obs
                w = j._in_map(j.data.site_xpos[j.tool_id])
                p = w + B @ off
                angle = float(np.degrees(rotation_error(j.place_rotation, B @ R)))
                current_rot = j.rot.copy()
                wanted = j.place_rotation @ R.T
                q = np.empty(4)
                mujoco.mju_mat2Quat(q, (current_rot.T @ wanted).ravel())
                if q[0] < 0:
                    q = -q
                scale = min(0.6, 0.12 / max(1e-8, 2 * np.arccos(min(1.0, q[0]))))
                q = (1 - scale) * np.array([1.0, 0.0, 0.0, 0.0]) + scale * q
                m = np.empty(9)
                mujoco.mju_quat2Mat(m, q / np.linalg.norm(q))
                j.rot = current_rot @ m.reshape(3, 3)
                # Ground the next wrist target in current measured part-to-hand offset.
                target = j.dest - j.rot @ off
                j.place += np.clip(0.55 * (target - j.place), -0.004, 0.004)
                self.prev = (p, angle, t)
                if angle < 15 and abs(p[1] - j.dest[1]) < 0.030:
                    self.good += 1
                else:
                    self.good = 0
                self.enabled = self.good >= 2
                row.update(
                    camera=name,
                    marker_pixels=n,
                    angle_deg=round(angle, 2),
                    part_map_m=p.round(4).tolist(),
                )
            row["advance"] = self.enabled
            row["travel_m"] = round(self.travel, 4)
            self.samples.append(row)
        if j.phase == "insert" and self.enabled:
            self.travel = min(0.29, self.travel + 0.0018)
        if t - self.first_time > 18 and j.phase in ("preinsert", "insert"):
            j._handoff("upper_pocket_alignment_not_verified")
            return
        return self.orig_policy()

    def goto(self, phase):
        j = self.job
        if j.phase == "preinsert" and phase == "insert" and not self.enabled:
            return
        if (
            j.phase == "insert"
            and phase == "lower"
            and (self.travel < 0.282 or not self.enabled)
        ):
            return
        if j.phase == "lower" and phase == "open":
            fresh = self.prev is not None and j.data.time - self.prev[2] < 0.24
            if (
                not fresh
                or self.prev[1] > 18
                or any(abs(self.prev[0] - j.dest) > [0.025, 0.021, 0.029])
            ):
                if j.stage_age > 3.5:
                    j._handoff("upper_pocket_seating_not_verified")
                return
        return self.orig_goto(phase)

    def navigation(self, station, slot=0, goal_offset_x=0.0):
        if self.job.phase == "insert":
            goal_offset_x = min(goal_offset_x, -0.295 + self.travel)
        return self.orig_nav(station, slot, goal_offset_x)

    def ik(self, point, rot, initial=None):
        j = self.job
        if j.phase in ("preinsert", "insert", "lower"):
            target = j._in_map(point)
            if j.phase == "insert":
                target[0] = min(target[0], j.place[0] - 0.29 + self.travel)
            target = self.guard.adjust(j, target)
            point = j._in_native(target)
        return self.orig_ik(point, rot, initial)
