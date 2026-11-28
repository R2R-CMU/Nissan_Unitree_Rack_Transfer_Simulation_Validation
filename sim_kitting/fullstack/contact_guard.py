"""Optional test-rig guard driven by simulated robot-to-fixture contact normal forces.

This diagnostic uses the simulated contact identities. Hardware would need a
calibrated force-sensing path and guard validation at the intended payload.
"""

import json
from pathlib import Path

import mujoco
import numpy as np


class FixtureContact(Exception):
    """A threshold crossing interrupts normal motion before the next integration."""


class RackContactGuard:
    def __init__(self, job, integrator, threshold, monitor_only=False):
        self.job = job
        self.integrator = integrator
        self.threshold = threshold
        self.monitor_only = monitor_only
        self.armed = True
        self.events = []
        self.trigger = None
        self.raw = []
        m = job.model
        self.fixture = set(job.source_geoms) | set(job.target_geoms)
        self.mechanism = set(np.flatnonzero(m.geom_contype & 17))
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.bodies = [m.body(int(b)).name for b in m.geom_bodyid]

    def contacts(self, m, d):
        warp = hasattr(self.integrator, "data")
        if warp:
            dd = self.integrator.data
            n = int(dd.nacon.numpy()[0])
            pairs = dd.contact.geom.numpy()[:n]
        else:
            pairs = d.contact.geom
        hit = []
        for idx, (a, b) in enumerate(pairs):
            if a in self.mechanism and b in self.fixture:
                hit.append((idx, a, b, -1))
            elif b in self.mechanism and a in self.fixture:
                hit.append((idx, b, a, 1))
        if not hit:
            return []
        if warp:
            # The free-base rack uses elliptic cones; the first constraint row is normal force.
            addresses = dd.contact.efc_address.numpy()[:n, 0]
            solved = dd.efc.force.numpy()[0]
            frames = dd.contact.frame.numpy()[:n]
        contacts = []
        for idx, robot, fixture, sign in hit:
            if warp:
                row = addresses[idx]
                if row < 0 or row >= len(solved):
                    continue
                normal = float(solved[row])
                direction = sign * frames[idx, 0, :]
            else:
                wrench = np.zeros(6)
                mujoco.mj_contactForce(m, d, idx, wrench)
                normal = float(wrench[0])
                direction = sign * d.contact[idx].frame[:3]
            if normal > 0.001:
                contacts.append(
                    {
                        "body": self.bodies[robot],
                        "fixture": self.names[fixture],
                        "normal_n": normal,
                        "away": direction.tolist(),
                    }
                )
        return contacts

    def __call__(self, m, d):
        self.integrator(m, d)
        contacts = self.contacts(m, d)
        if not contacts:
            return
        self.raw.append(
            {"time": float(d.time), "phase": self.job.phase, "contacts": contacts}
        )
        strongest = max(contacts, key=lambda c: c["normal_n"])
        if self.trigger is None and strongest["normal_n"] >= self.threshold:
            self.trigger = dict(time=float(d.time), phase=self.job.phase, **strongest)
            if self.armed and not self.monitor_only:
                self.armed = False
                raise FixtureContact()

    def unload(self, record):
        j = self.job
        m, d = j.model, j.data
        start = float(d.time)
        j._goto("relieve_fixture_contact")
        # Discard the old walking horizon. Its upcoming steps were planned towards
        # the rack before contact and can keep driving the shoulder into the fixture.
        gait = getattr(j._leg, "__self__", None)
        if gait is not None and hasattr(gait, "reference"):
            gait.reference = None
        initial = d.site_xpos[j.tool_id].copy()
        away = np.array(self.trigger["away"])
        hand = self.trigger["body"].startswith(
            ("right_wrist", "right_hand", "right_elbow")
        )
        # Give the contacted surface clearance and draw the hand towards the rack opening.
        step = 0.045 * away if hand else np.zeros(3)
        step[0] -= 0.035
        jac = np.zeros((3, m.nv))
        rotjac = np.zeros_like(jac)
        for tick in range(600):
            age = float(d.time) - start
            if tick % 10 == 0:
                j._leg(np.array([-0.30 if age < 0.92 else 0.0, 0.0, 0.0]))
            torque = j.kp * (j.targetq - d.qpos[j.qadr]) - j.kd * d.qvel[j.dadr]
            torque[j.upper] += d.qfrc_bias[j.dadr[j.upper]]
            mujoco.mj_jacSite(m, d, jac, rotjac, j.tool_id)
            target = initial + step * np.clip(age / 0.32, 0, 1)
            force = 210.0 * (target - d.site_xpos[j.tool_id]) - 15.0 * (jac @ d.qvel)
            force *= min(1.0, 12.0 / max(1e-9, np.linalg.norm(force)))
            # Act only through existing motors; feet, hand, payload and rack keep evolving.
            torque[j.arm_a] = (
                d.qfrc_bias[j.arm_d]
                + jac[:, j.arm_d].T @ force
                - 1.75 * d.qvel[j.arm_d]
            )
            d.ctrl[:] = np.clip(torque, j.robot_limits[:, 0], j.robot_limits[:, 1])
            self(m, d)
            if tick % 10 == 9:
                record()
        j.status = "operator_required"
        j._goto("fixture_contact_guard")
        self.events.append(
            {
                "time": float(d.time),
                "phase": j.phase,
                "fell": bool(d.qpos[2] < 0.52),
                "final_grip_pads": sorted(j._contacts()[0]),
                "part_on_floor": bool(j._contacts()[-1]),
            }
        )

    def write(self, out):
        out = Path(out)
        with (out / "fixture-contacts.jsonl").open("w") as f:
            for observation in self.raw:
                f.write(json.dumps(observation) + "\n")
        trigger = self.trigger
        after = [
            row
            for row in self.raw
            if trigger
            and trigger["time"] - 0.0001 <= row["time"] <= trigger["time"] + 1.201
        ]
        tail = [row for row in after if row["time"] >= trigger["time"] + 0.90]

        def stats(rows):
            return {
                "active_steps": len(rows),
                "peak_single_point_normal_n": max(
                    (c["normal_n"] for row in rows for c in row["contacts"]),
                    default=0.0,
                ),
                "sum_normal_impulse_ns": sum(
                    c["normal_n"] for row in rows for c in row["contacts"]
                )
                * self.job.model.opt.timestep,
            }

        return {
            "threshold_n": self.threshold,
            "monitor_only": self.monitor_only,
            "trigger": trigger,
            "events": self.events,
            "all_motion": stats(self.raw),
            "first_1_2_s_from_trigger": stats(after),
            "final_0_3_s_of_response": stats(tail),
            "source": "MuJoCo Warp elliptic contact constraint forces"
            if hasattr(self.integrator, "data")
            else "Native MuJoCo contact solver",
        }
