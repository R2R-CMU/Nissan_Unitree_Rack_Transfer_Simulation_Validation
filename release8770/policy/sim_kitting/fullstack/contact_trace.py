"""Capture one stock unit's peak solved hand and fixture contacts every physics step."""

from pathlib import Path

import numpy as np
import warp as wp

from sim_kitting.fullstack.warp_cycle import WarpTorqueCycle


@wp.kernel
def record_contacts(
    geom: wp.array(dtype=wp.vec2i),
    pos: wp.array(dtype=wp.vec3),
    rows: wp.array2d(dtype=int),
    force: wp.array2d(dtype=float),
    count: wp.array(dtype=int),
    sim_time: wp.array(dtype=float),
    role: wp.array(dtype=int),
    ticks: wp.array(dtype=int),
    timestamp: wp.array(dtype=float),
    normal: wp.array2d(dtype=float),
    pairs: wp.array2d(dtype=wp.vec2i),
    positions: wp.array2d(dtype=wp.vec3),
):
    step = ticks[0]
    if step < timestamp.shape[0]:
        timestamp[step] = sim_time[0]
        for i in range(count[0]):
            a = geom[i][0]
            b = geom[i][1]
            if role[a] == 1:
                a, b = b, a
            channel = role[a] - 2
            if role[b] == 1 and channel >= 0 and channel <= 1:
                row = rows[i, 0]
                if row >= 0 and row < force.shape[1]:
                    value = force[0, row]
                    if value > normal[step, channel]:
                        normal[step, channel] = value
                        pairs[step, channel] = wp.vec2i(a, b)
                        positions[step, channel] = pos[i]
    ticks[0] += 1


class ContactTraceCycle(WarpTorqueCycle):
    def __init__(self, job, output, **cycle_options):
        self.output = Path(output)
        m = job.model
        roles = []
        for geom in range(m.ngeom):
            body = m.body(int(m.geom_bodyid[geom])).name
            if body == job.part_name:
                roles.append(1)
            elif body.startswith("right_hand_") or body == "right_wrist_yaw_link":
                roles.append(2)
            elif body in ("source_cart", "target_cart") or m.geom(geom).name == "floor":
                roles.append(3)
            else:
                roles.append(0)
        device = "cuda:0"
        slots = round((job.order_timeout + 5) * len(job.orders) / m.opt.timestep)
        self.role_template = np.array(roles, np.int32)
        self.role_template[self.role_template == 1] = 0
        self.active_unit = job.part_name
        self.roles = wp.array(np.array(roles, np.int32), dtype=int, device=device)
        self.ticks = wp.zeros(1, dtype=int, device=device)
        self.clock = wp.zeros(slots, dtype=float, device=device)
        self.normal = wp.zeros((slots, 2), dtype=float, device=device)
        self.pairs = wp.zeros((slots, 2), dtype=wp.vec2i, device=device)
        self.positions = wp.zeros((slots, 2), dtype=wp.vec3, device=device)
        super().__init__(job, **cycle_options)

    def control_cycle(self, job):
        if job.part_name != self.active_unit:
            codes = self.role_template.copy()
            codes[job.model.geom_bodyid == job.part_body] = 1
            self.roles.assign(codes)
            self.active_unit = job.part_name
        return super().control_cycle(job)

    def _audit_hands(self):
        super()._audit_hands()
        d = self.data
        wp.launch(
            record_contacts,
            dim=1,
            inputs=[
                d.contact.geom,
                d.contact.pos,
                d.contact.efc_address,
                d.efc.force,
                d.nacon,
                d.time,
                self.roles,
                self.ticks,
                self.clock,
                self.normal,
                self.pairs,
                self.positions,
            ],
            device=self.device,
        )

    def evidence(self):
        report = super().evidence()
        count = int(self.ticks.numpy()[0])
        if count > self.clock.shape[0]:
            raise RuntimeError("Force-trace capacity exceeded.")
        time = self.clock.numpy()[:count]
        force = self.normal.numpy()[:count]
        pairs = self.pairs.numpy()[:count]
        xyz = self.positions.numpy()[:count]
        np.savez_compressed(
            self.output / "contact-trace.npz",
            time=time,
            force_n=force,
            pair_geom_indices=pairs,
            position_m=xyz,
        )
        peaks = {}
        for channel, label in enumerate(("right_hand_to_part", "part_to_fixture")):
            if count and force[:, channel].max() > 0:
                i = int(force[:, channel].argmax())
                a, b = map(int, pairs[i, channel])
                peaks[label] = {
                    "time_s": float(time[i]),
                    "normal_n": float(force[i, channel]),
                    "position_world_m": xyz[i, channel].tolist(),
                    "geom_indices": [a, b],
                    "geom_names": [self.geom_names[a], self.geom_names[b]],
                    "body_names": [self.body_names[a], self.body_names[b]],
                }
        report["time_resolved_force_peaks"] = {
            "every_physics_step": True,
            "samples": count,
            "timestep_s": float(self.host_model.opt.timestep),
            "channels": peaks,
        }
        return report
