"""Drive the loaded aisle transfer from a separate free-base G1 gait simulation.

The walking world carries an equivalent ballast. Its measured, unscaled pelvis
XY drives the supported manipulation world's two mobile-base position actuators.
Dex3 contacts the free part throughout; there is no object pose or attachment
override. Docking, body attitude and vertical support stay in the rack model.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps

from .aisle import HOME, KD, KP, Walk, model as walking_model
from ..kitting_sim import KittingSim, PARTS
from ..physics.industrial_cell import AISLE_X

CARRY_CLEARANCE = .10


class LoadedWalk:
    def __init__(self, start, goal, payload):
        self.model = walking_model(payload, 0.85)
        self.model.vis.headlight.ambient[:] = (0.62, 0.65, 0.67)
        self.model.vis.headlight.diffuse[:] = (0.92, 0.91, 0.88)
        self.model.vis.headlight.specular[:] = (0.1, 0.1, 0.1)
        self.data = mujoco.MjData(self.model)
        self.data.qpos[:2] = start
        mujoco.mj_forward(self.model, self.data)
        self.controller = Walk()
        self.target = HOME.copy()
        self.action = np.zeros(12, np.float32)
        self.start, self.goal = np.asarray(start), np.asarray(goal)
        self.floor = self.model.geom("floor").id
        self.ankles = {
            self.model.body(side + "_ankle_roll_link").id: i for i, side in enumerate(("left", "right"))
        }
        self.previous = [False, False]
        self.footfalls = [0, 0]
        self.steps = self.dwell = 0
        self.fallen = self.arrived = False
        self.lowest = float("inf")
        self._renderer = None

    def advance(self, seconds):
        dt = self.model.opt.timestep
        for _ in range(round(seconds / dt)):
            d = self.data
            d.ctrl[:] = KP * (self.target - d.qpos[7:]) - KD * d.qvel[6:]
            mujoco.mj_step(self.model, d)
            self.steps += 1
            self.lowest = min(self.lowest, float(d.qpos[2]))
            grounded = [False, False]
            for contact in d.contact[: d.ncon]:
                a, b = contact.geom
                if self.floor not in (a, b):
                    continue
                body = self.model.geom_bodyid[b if a == self.floor else a]
                if body in self.ankles:
                    grounded[self.ankles[body]] = True
                elif d.time > 0.5:
                    self.fallen = True
            for i, present in enumerate(grounded):
                self.footfalls[i] += int(d.time > 0.65 and present and not self.previous[i])
            self.previous = grounded
            if d.qpos[2] < 0.52:
                self.fallen = True
            delta = self.goal - d.qpos[:2]
            if np.linalg.norm(delta) < 0.095 and d.time > 1:
                self.dwell += 1
            else:
                self.dwell = 0
            if self.dwell * dt >= 0.4:
                self.arrived = True
            if self.steps % 10 == 0:
                rot = np.empty(9)
                mujoco.mju_quat2Mat(rot, d.qpos[3:7])
                rot = rot.reshape(3, 3)
                yaw = math.atan2(rot[1, 0], rot[0, 0])
                command = np.r_[
                    np.clip(rot[:2, :2].T @ (delta * 1.15), [-0.28, -0.30], [0.28, 0.30]),
                    np.clip(-yaw, -0.32, 0.32),
                ]
                if d.time < 0.8:
                    command[:] = 0.0
                phase = d.time / 0.8 * 2 * np.pi
                obs = np.r_[
                    d.qvel[3:6] * 0.25,
                    -rot[2, :],
                    command * [2, 2, 0.25],
                    d.qpos[7:] - HOME,
                    d.qvel[6:] * 0.05,
                    self.action,
                    np.sin(phase),
                    np.cos(phase),
                ].astype(np.float32)
                self.action = self.controller(obs)
                self.target = HOME + self.action * 0.25
        return self.data.qpos[:2].copy()

    def image(self):
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, height=360, width=280)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [self.data.qpos[0], self.data.qpos[1], 0.73]
        cam.azimuth = 153
        cam.elevation = -13
        cam.distance = 2.15
        self._renderer.update_scene(self.data, camera=cam)
        # Ground graduations in the tracking camera make actual measured travel
        # visible. These are visual markers and have no contact geometry.
        scene = self._renderer.scene
        origin_x = float(self.start[0])
        for y in np.arange(self.start[1] - 0.75, self.goal[1] + 1.0, 0.25):
            mujoco.mjv_initGeom(
                scene.geoms[scene.ngeom],
                mujoco.mjtGeom.mjGEOM_BOX,
                np.array([0.48, 0.004, 0.001]),
                np.array([origin_x, y, 0.001]),
                np.eye(3).ravel(),
                np.array([0.78, 0.78, 0.67, 1.0], np.float32),
            )
            scene.ngeom += 1
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()


class CoupledSim(KittingSim):
    """Experimental walking-assisted carry; no changes to the base task policy."""

    def __init__(self, *args, **kwargs):
        kwargs.setdefault("workcell", "industrial")
        if kwargs["workcell"] == "bench":
            raise ValueError("Select a factory workcell for walking-assisted carry.")
        self.walk = None
        self.coupling_stage = "supported"
        self.trace = []
        self.tracking_sq = 0.0
        self.tracking_count = 0
        self.max_tracking_error = 0.0
        self.grasp_samples = self.bilateral_samples = 0
        self.handoff_xy = None
        self.docking_time = 0.0
        self.final_walk = None
        super().__init__(*args, **kwargs)

    def _set(self, phase, duration, **kwargs):
        if phase == "carry":
            current = np.array([self.data.qpos[self.dock_q], self.data.qpos[self.base_q]])
            # The part's trailing edge needs space while passing neighboring bays.
            goal = np.array([AISLE_X-CARRY_CLEARANCE, kwargs["base"]])
            self.finger_reference=self.data.qpos[self.fing_q].copy()
            self.grip_preload=self.data.ctrl[self.fing_act].copy()
            self.walk = LoadedWalk(current, goal, float(PARTS[self.part_type]["mass"]))
            self.coupling_stage = "walking"
            self.event("walking_carry_started", start_xy=current.tolist(), goal_xy=goal.tolist())
            duration = 45.0
        elif phase=="preplace" and self.walk:
            kwargs["point"]=np.asarray(kwargs["point"])-[CARRY_CLEARANCE,0,0]
            kwargs["dock"]=self.walk.goal[0]
        elif phase=="align_at_entry" and self.walk:
            # Keep the parent rack controller's measured in-hand alignment and
            # bring the support back to its normal pre-insertion docking pose.
            kwargs["dock"]=AISLE_X
            duration=max(duration,1.0)
        elif phase=="insert_target" and self.walk:
            duration+=.25
        super()._set(phase, duration, **kwargs)

    def _carry_setpoint(self):
        walk = self.walk
        if self.coupling_stage == "walking":
            xy = walk.advance(self.dt)
            if walk.fallen or walk.data.time >= 40:
                self._intervene("walking controller lost balance or timed out")
                return
            if walk.arrived:
                self.coupling_stage = "dock_alignment"
                self.handoff_xy = xy.copy()
                self.final_walk = walk.data.qpos[:3].tolist()
                self.event("walking_waypoint_reached", foot_contacts=walk.footfalls.copy(), xy=xy.tolist())
        else:
            self.docking_time += self.dt
            u = min(1.0, self.docking_time / 1.2)
            xy = self.handoff_xy + (walk.goal - self.handoff_xy) * (u * u * (3 - 2 * u))
            if self.docking_time >= 1.75:
                self.coupling_stage = "supported"
                self._phase_elapsed = self._phase_duration - self.dt
                self.event("supported_dock_aligned", xy=xy.tolist())
        # Both drives use live measured displacement while the aisle controller
        # walks. The smooth supported approach above starts only at handoff.
        self._q0[self.base_a] = self._q1[self.base_a] = xy[1]
        self._q0[self.dock_a] = self._q1[self.dock_a] = xy[0]

    def _support_grasp(self):
        # Retain the measured finger posture and its closing preload against
        # load-driven creep. Unitree's joint torque and position limits apply.
        error=self.finger_reference-self.data.qpos[self.fing_q]
        cmd=self.grip_preload+3.*error-.07*self.data.qvel[self.fing_d]
        limits=self.model.actuator_ctrlrange[self.fing_act]
        cmd=np.clip(cmd,limits[:,0],limits[:,1])
        self._q0[self.fing_act]=self._q1[self.fing_act]=cmd

    def step(self, seconds=0.1):
        if not math.isfinite(seconds) or not 0 <= seconds <= 60:
            raise ValueError("step duration must be 0..60 seconds")
        remaining = round(seconds / self.dt)
        while remaining > 0:
            if self.status == "running" and self.phase == "carry":
                self._carry_setpoint()
                self._support_grasp()
                super().step(self.dt)
                remaining -= 1
                if self.walk is not None and self.coupling_stage == "walking":
                    actual = np.array([self.data.qpos[self.dock_q], self.data.qpos[self.base_q]])
                    observed = self.walk.data.qpos[:2]
                    err = float(np.linalg.norm(actual - observed))
                    self.tracking_sq += err * err
                    self.tracking_count += 1
                    self.max_tracking_error = max(self.max_tracking_error, err)
                    self.grasp_samples += 1
                    self.bilateral_samples += int(self._bilateral())
                    if self.tracking_count % 25 == 1:
                        self.trace.append(
                            [
                                round(self.sim_time, 4),
                                *np.round(observed, 5).tolist(),
                                *np.round(actual, 5).tolist(),
                                *self.walk.previous,
                            ]
                        )
            elif self.status=="running" and self.walk and self.phase in ("preplace","align_at_entry","insert_target","place"):
                self._support_grasp()
                super().step(self.dt)
                remaining-=1
            else:
                count = remaining
                if self.status == "running":
                    count = min(
                        count, max(1, math.ceil((self._phase_duration - self._phase_elapsed) / self.dt))
                    )
                super().step(count * self.dt)
                remaining -= count
        return self.snapshot()

    def gait_stats(self):
        if self.walk is None:
            return {"stage": self.coupling_stage, "ground_contacts": [0, 0]}
        w = self.walk
        return {
            "stage": self.coupling_stage,
            "ground_contacts": w.footfalls.copy(),
            "waypoint_reached": w.arrived,
            "walker_fell": w.fallen,
            "duration_walking_s": round(w.data.time, 4),
            "min_walker_pelvis_z_m": round(w.lowest, 5) if math.isfinite(w.lowest) else None,
            "start_xy_m": w.start.tolist(),
            "goal_xy_m": w.goal.tolist(),
            "reached_pelvis_xyz_m": self.final_walk,
            "measured_tracking_rms_m": round(math.sqrt(self.tracking_sq / max(1, self.tracking_count)), 6),
            "measured_tracking_max_m": round(self.max_tracking_error, 6),
            "walking_samples": self.grasp_samples,
            "bilateral_grasp_samples": self.bilateral_samples,
        }

    def snapshot(self):
        return super().snapshot() | {"walking_coupling": self.gait_stats()}

    def render(self, width=640, height=360, camera="overview"):
        frame = super().render(width, height, camera)
        if self.walk is None or self.coupling_stage != "walking":
            return frame
        image = Image.new("RGB", (width, height), "#172131")
        divide = round(width * 0.65)
        strip = max(22, height // 14)
        camera_view = Image.fromarray(frame)
        camera_view.thumbnail((divide - 5, height - strip))
        image.paste(camera_view, (0, strip + (height - strip - camera_view.height) // 2))
        gait_view = ImageOps.fit(Image.fromarray(self.walk.image()), (width - divide, height - strip))
        image.paste(gait_view, (divide, strip))
        draw = ImageDraw.Draw(image)
        font = ImageFont.load_default(size=max(12, strip // 2))
        draw.text((8, 4), "Dex3 and free part", fill="white", font=font)
        draw.text((divide + 7, 4), "Free-base gait", fill="white", font=font)
        return np.asarray(image)

    def close(self):
        if self.walk:
            self.walk.close()
        super().close()


def experiment(seed=1):
    results = []
    for kind, source, target in [("air_duct", 1, 2), ("a_pillar_trim", 0, 1), ("sill_trim", 2, 0)]:
        sim = CoupledSim(seed=seed, part_type=kind, source_slot=source, target_slot=target)
        sim.command("start")
        try:
            while sim.status == "running" and sim.sim_time < 80:
                sim.step(0.06)
            truth = sim.truth()
            error = math.dist(truth["part_xyz"], truth["target_xyz"])
            gait = sim.gait_stats()
            passed = (
                sim.status == "completed"
                and gait.get("waypoint_reached")
                and min(gait["ground_contacts"]) >= 2
                and not gait["walker_fell"]
                and error <= 0.05
                and truth["released"]
                and not sim.drops
            )
            results.append(
                {
                    "part_type": kind,
                    "source_slot": source,
                    "target_slot": target,
                    "seed": seed,
                    "status": sim.status,
                    "passed": bool(passed),
                    "cycle_s": sim.snapshot()["cycle_time_s"],
                    "drops": sim.drops,
                    "interventions": sim.interventions,
                    "free_part": True,
                    "released": truth["released"],
                    "actual_placement_error_m": round(error, 6),
                    "gait": gait,
                    "trace_t_walker_xy_base_xy_feet": sim.trace,
                }
            )
        finally:
            sim.close()
    return {
        "scope": "One-way co-simulation, same simulation clock. A free-base 12-joint G1 with equivalent ballast drives the rack base's XY during loaded travel. The rack world's finger contacts and free part remain dynamic. Body attitude, height and final docking are supported. Hand and rack forces do not feed back into the walking model.",
        "results": results,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    report = experiment(args.seed)
    if args.out:
        args.out.write_text(json.dumps(report, indent=2) + "\n")
    print(
        [
            (r["part_type"], r["status"], r["gait"]["ground_contacts"], r["actual_placement_error_m"])
            for r in report["results"]
        ]
    )
