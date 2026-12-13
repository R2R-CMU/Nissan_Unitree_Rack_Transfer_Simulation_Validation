"""Run the same clipped joint PD law on the device between MuJoCo's two step stages."""

import mujoco
import mujoco_warp as mjw
import numpy as np
import warp as wp

from .warp_backend import WarpStepper
from .solver_capacity import SolverCapacityError


@wp.kernel
def joint_torques(
    qpos: wp.array2d(dtype=float),
    qvel: wp.array2d(dtype=float),
    bias: wp.array2d(dtype=float),
    ctrl: wp.array2d(dtype=float),
    qadr: wp.array(dtype=int),
    dadr: wp.array(dtype=int),
    upper: wp.array(dtype=int),
    targets: wp.array(dtype=float),
    kp: wp.array(dtype=float),
    kd: wp.array(dtype=float),
    lo: wp.array(dtype=float),
    hi: wp.array(dtype=float),
):
    i = wp.tid()
    raw = kp[i] * (targets[i] - qpos[0, qadr[i]]) - kd[i] * qvel[0, dadr[i]]
    if upper[i]:
        raw += bias[0, dadr[i]]
    ctrl[0, i] = wp.clamp(raw, lo[i], hi[i])


@wp.kernel
def count_peaks(
    ncontacts: wp.array(dtype=int),
    nconstraints: wp.array(dtype=int),
    peaks: wp.array(dtype=int),
):
    peaks[0] = wp.max(peaks[0], ncontacts[0])
    peaks[1] = wp.max(peaks[1], nconstraints[0])


class WarpTorqueCycle(WarpStepper):
    """Compute current gravity compensation at 500 Hz; fetch sensors and contacts at 50 Hz."""

    def __init__(
        self,
        job,
        device="cuda:0",
        resting_manifolds=False,
        njmax=None,
        nconmax=None,
        fused=False,
        guard_capacity=False,
    ):
        super().__init__(
            job.model,
            job.data,
            device=device,
            capture_step=False,
            njmax=njmax,
            nconmax=nconmax,
        )
        self.nsteps = round(0.020 / job.model.opt.timestep)
        self.guard_capacity = guard_capacity
        self.overflow_bits = 0
        if self.nsteps < 1 or not np.isclose(
            self.nsteps * job.model.opt.timestep, 0.020
        ):
            raise ValueError("Choose a timestep that divides the 20 ms control period.")
        if (
            not self.device.is_cuda
            or job.model.opt.integrator != mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        ):
            raise ValueError(
                "The torque-cycle benchmark requires CUDA and implicitfast."
            )
        m, d = self.model, self.data
        n = job.model.nu
        with wp.ScopedDevice(self.device):
            qadr = wp.array(np.asarray(job.qadr, np.int32), dtype=wp.int32)
            dadr = wp.array(np.asarray(job.dadr, np.int32), dtype=wp.int32)
            upper_mask = np.zeros(n, np.int32)
            upper_mask[job.upper] = 1
            upper = wp.array(upper_mask, dtype=wp.int32)
            lo = wp.array(np.asarray(job.robot_limits[:, 0], np.float32), dtype=float)
            hi = wp.array(np.asarray(job.robot_limits[:, 1], np.float32), dtype=float)
            self.targets = wp.empty(n, dtype=float)
            self.kp = wp.empty(n, dtype=float)
            self.kd = wp.empty(n, dtype=float)
            # Keep argument arrays alive for the lifetime of the captured graph.
            self.args = [
                d.qpos,
                d.qvel,
                d.qfrc_bias,
                d.ctrl,
                qadr,
                dadr,
                upper,
                self.targets,
                self.kp,
                self.kd,
                lo,
                hi,
            ]
            self.peaks = wp.zeros(2, dtype=int)
            # Queue the complete readback on one stream and wait once each control frame.
            self.return_fields = {
                "qpos": d.qpos,
                "qvel": d.qvel,
                "ctrl": d.ctrl,
                "time": d.time,
                "ncon": d.nacon,
                "peaks": self.peaks,
                "contact_geoms": d.contact.geom,
                "contact_rows": d.contact.efc_address,
                "contact_forces": d.efc.force,
            }
            if guard_capacity:
                # MJWarp 4 latches these per-world bits until the next data reset.
                # Read them on the existing frame stream before accepting observations.
                self.return_fields["overflow"] = d.overflow
            if job.model.na:
                self.return_fields["act"] = d.act
            self.host = {
                name: wp.empty_like(field, device="cpu", pinned=True)
                for name, field in self.return_fields.items()
            }
            self.views = {name: buf.numpy() for name, buf in self.host.items()}
            self.commands = {
                name: wp.empty_like(getattr(self, name), device="cpu", pinned=True)
                for name in ("targets", "kp", "kd")
            }
            self.command_views = {
                name: buf.numpy() for name, buf in self.commands.items()
            }
            self.resting_manifolds = None
            if resting_manifolds:
                from .warp_stock_support import RestingStockManifolds

                self.resting_manifolds = RestingStockManifolds(job, self)
            self.fused = fused
            if fused:
                from importlib.metadata import version

                from mujoco_warp._src import forward, solver

                if version("mujoco-warp") != "3.5.0" or job.model.opt.enableflags:
                    raise ValueError(
                        "The fused experiment uses the standard 3.5.0 rack dynamics."
                    )
            with wp.ScopedCapture(
                device=self.device, force_module_load=False
            ) as capture:
                if self.resting_manifolds:
                    self.resting_manifolds.step1(fused=fused)
                elif fused:
                    forward.fwd_position(m, d, factorize=False)
                    forward.fwd_velocity(m, d)
                else:
                    mjw.step1(m, d)
                wp.launch(joint_torques, dim=n, inputs=self.args)
                if fused:
                    # Match upstream forward()'s fused inertia factorization/solve.
                    # The optical controller reads host sensors after the control period.
                    forward.fwd_actuation(m, d)
                    forward.fwd_acceleration(m, d, factorize=True)
                    solver.solve(m, d)
                    forward.implicit(m, d)
                else:
                    mjw.step2(m, d)
                self._audit_hands()
                wp.launch(count_peaks, dim=1, inputs=[d.nacon, d.nefc, self.peaks])
            self.cycle_graph = capture.graph

    def control_cycle(self, job):
        m, d = job.model, job.data
        if np.any(d.qfrc_applied) or np.any(d.xfrc_applied):
            raise ValueError(
                "The hardware-style torque-cycle experiment supports joint actuators only."
            )
        with wp.ScopedDevice(self.device):
            if self.resting_manifolds:
                self.resting_manifolds.select(job.part_name)
            for name, values in (
                ("targets", job.targetq),
                ("kp", job.kp),
                ("kd", job.kd),
            ):
                self.command_views[name][:] = values
                wp.copy(getattr(self, name), self.commands[name])
            for _ in range(self.nsteps):
                wp.capture_launch(self.cycle_graph)
            for name, field in self.return_fields.items():
                wp.copy(self.host[name], field)
            wp.synchronize_stream(wp.get_stream(self.device))
            data = self.views
            d.qpos[:] = data["qpos"][0]
            d.qvel[:] = data["qvel"][0]
            d.ctrl[:] = data["ctrl"][0]
            d.time = float(data["time"][0])
            if m.na:
                d.act[:] = data["act"][0]
            self.max_contacts, self.max_constraints = map(int, data["peaks"])
            if self.guard_capacity:
                self.overflow_bits |= int(data["overflow"][0])
                if (self.overflow_bits or self.max_contacts >= self.data.naconmax
                        or self.max_constraints >= self.data.njmax):
                    raise SolverCapacityError(
                        f"Solver capacity reached at {d.time:.3f} s. Contacts "
                        f"{self.max_contacts}/{self.data.naconmax}, constraints "
                        f"{self.max_constraints}/{self.data.njmax}, overflow flags {self.overflow_bits}."
                    )
            if (
                self.max_contacts > self.data.naconmax
                or self.max_constraints > self.data.njmax
            ):
                raise RuntimeError(
                    f"Warp exceeded its contact buffers at {d.time:.3f} s"
                )
            if not (np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()):
                raise FloatingPointError(f"Nonfinite Warp state at {d.time:.3f} s")
            mujoco.mj_forward(m, d)
            self.steps += self.nsteps
            self._sample_warp_contacts(
                int(data["ncon"][0]),
                (data["contact_geoms"], data["contact_rows"], data["contact_forces"]),
            )

    def evidence(self):
        out = super().evidence()
        out["solver_capacity"] = {
            "profile": "compact-15" if self.guard_capacity else "full",
            "contact_rows": self.data.naconmax,
            "constraint_rows": self.data.njmax,
            "overflow_flags": self.overflow_bits if self.guard_capacity else None,
        }
        out["integrator_api"] = (
            "mujoco_warp.step1 + joint PD torque kernel + mujoco_warp.step2"
        )
        out["torque_hz"] = round(1.0 / self.host_model.opt.timestep)
        out["physical_contact_audit"]["sample_period_steps"] = self.nsteps
        out["sensor_hz"] = 50
        if self.fused:
            out["integrator_api"] = (
                "MuJoCo Warp fused inertia factor/solve, joint PD torque, Newton contact solve, implicitfast; observations on host at 50 Hz"
            )
        if self.resting_manifolds:
            out["idle_shelf_manifolds"] = {
                "retained_directions": 8,
                "retain_deepest": True,
                "active_part_full_manifold": True,
                "redundant_points_removed": int(
                    self.resting_manifolds.count.numpy()[0]
                ),
            }
        return out
