"""Single-world MuJoCo Warp integrator for the same live MjModel used by the controller."""

import time
from importlib.metadata import version

import mujoco
import mujoco_warp as mjw
import numpy as np
import warp as wp


@wp.kernel
def count_hand_contacts(
    geom: wp.array(dtype=wp.vec2i),
    frame: wp.array(dtype=wp.mat33),
    rows: wp.array2d(dtype=int),
    normals: wp.array2d(dtype=float),
    ncon: wp.array(dtype=int),
    part_id: wp.array(dtype=int),
    side_id: wp.array(dtype=int),
    counts: wp.array2d(dtype=int),
    peaks: wp.array2d(dtype=float),
    arm_group: wp.array(dtype=int),
    body_contacts: wp.array(dtype=int),
    body_peaks: wp.array(dtype=float),
):
    i = wp.tid()
    if i < ncon[0]:
        row = rows[i, 0]
        if row >= 0 and row < normals.shape[1]:
            force = normals[0, row]
            if force > 0.001:
                pair = geom[i]
                a = pair[0]
                b = pair[1]
                group_a = arm_group[a]
                group_b = arm_group[b]
                if group_a >= 0 and group_b >= 0 and group_a != group_b:
                    key = wp.int32(2)
                    if group_a == 2 or group_b == 2:
                        key = wp.min(group_a, group_b)
                    wp.atomic_add(body_contacts, key, 1)
                    wp.atomic_max(body_peaks, key, force)
                which = part_id[a]
                side = side_id[b]
                support_normal = -frame[i][0, 2]
                if which < 0:
                    which = part_id[b]
                    side = side_id[a]
                    support_normal = frame[i][0, 2]
                if which >= 0 and side >= 0:
                    wp.atomic_add(counts, which, side, 1)
                    wp.atomic_max(peaks, which, side, force)
                    if (side == 3 or side == 4) and support_normal > 0.17:
                        wp.atomic_add(counts, which, 5, 1)
                        wp.atomic_max(peaks, which, 5, force)


class WarpStepper:
    """Keep dynamics on the selected device. The host copy supplies MuJoCo query APIs.

    State is uploaded once, after initialization. Only actuator commands and applied
    forces cross back to the device. Host forward kinematics can never move a body.
    """

    def __init__(
        self, model, data, device="cuda:0", nconmax=None, njmax=None, capture_step=True
    ):
        self.device = wp.get_device(device)
        self.host_model = model
        self.steps = 0
        self.wall_start = time.perf_counter()
        self.max_contacts = 0
        self.max_constraints = 0
        self.contact_samples = 0
        self.bilateral_samples = 0
        self.destination_support_samples = 0
        self.ground_hit_samples = 0
        self.fixture_peaks = {}
        self.final_contacts = {}
        self.geom_names = [model.geom(i).name for i in range(model.ngeom)]
        self.body_names = [model.body(int(b)).name for b in model.geom_bodyid]
        self.workpiece_names = {
            model.body(int(model.jnt_bodyid[i])).name
            for i in range(model.njnt)
            if model.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE
            and (
                model.body(int(model.jnt_bodyid[i])).name == "part"
                or model.body(int(model.jnt_bodyid[i])).name.startswith("part_")
            )
        }
        self.workpiece_counts = {
            name: {"bilateral": 0, "shelf": 0, "floor": 0}
            for name in sorted(self.workpiece_names)
        }
        self.workpiece_final = {}
        if nconmax is None:
            nconmax = max(256, 48 * len(self.workpiece_names))
        if njmax is None:
            njmax = max(768, 128 * len(self.workpiece_names))
        if model.nmocap or model.neq:
            raise ValueError(
                "The rack experiment requires directly simulated bodies without mocap or welds."
            )
        with wp.ScopedDevice(self.device):
            self.model = mjw.put_model(model)
            self.data = mjw.put_data(
                model, data, nworld=1, nconmax=nconmax, njmax=njmax
            )
            self._ordered_parts = sorted(self.workpiece_names)
            part_index = {name: i for i, name in enumerate(self._ordered_parts)}
            hand_ids = []
            arm_groups = []
            for name, geom_name in zip(self.body_names, self.geom_names):
                side = -1
                group = -1
                for i, label in enumerate(("left", "right")):
                    if (
                        name.startswith(label + "_hand_")
                        or name == label + "_wrist_yaw_link"
                    ):
                        side = i
                    if (
                        name.startswith((label + "_hand_", label + "_wrist_"))
                        or name == label + "_elbow_link"
                    ):
                        group = i
                if name in ("torso_link", "pelvis") or name.endswith(
                    ("_hip_roll_link", "_hip_yaw_link", "_knee_link")
                ):
                    group = 2
                if geom_name == "floor":
                    side = 2
                if geom_name.startswith("target_") and geom_name.endswith("_shelf"):
                    side = 3
                if geom_name.startswith("target_") and (
                    "_saddle" in geom_name or "_dunnage" in geom_name
                ):
                    side = 4
                hand_ids.append(side)
                arm_groups.append(group)
            self._arm_group = wp.array(np.array(arm_groups, np.int32), dtype=int)
            self._body_contact = wp.zeros(3, dtype=int)
            self._body_peak = wp.zeros(3, dtype=float)
            self._hand_geom = wp.array(np.array(hand_ids, np.int32), dtype=int)
            self._part_geom = wp.array(
                np.array([part_index.get(n, -1) for n in self.body_names], np.int32),
                dtype=int,
            )
            shape = (max(1, len(part_index)), 6)
            self._hand_counts = wp.zeros(shape, dtype=int)
            self._hand_peaks = wp.zeros(shape, dtype=float)
            self.graph = None
            if self.device.is_cuda and capture_step:
                with wp.ScopedCapture(
                    device=self.device, force_module_load=False
                ) as capture:
                    mjw.step(self.model, self.data)
                    self._audit_hands()
                self.graph = capture.graph

    def __call__(self, model, data):
        if model is not self.host_model:
            raise ValueError("Create a new WarpStepper when replacing the model.")
        with wp.ScopedDevice(self.device):
            if model.nu:
                self.data.ctrl.assign(np.asarray(data.ctrl, np.float32)[None, :])
            # External forces are optional; avoid transfers when absent.
            if np.any(data.qfrc_applied) or getattr(self, "_joint_force", False):
                self.data.qfrc_applied.assign(
                    np.asarray(data.qfrc_applied, np.float32)[None, :]
                )
                self._joint_force = bool(np.any(data.qfrc_applied))
            if np.any(data.xfrc_applied) or getattr(self, "_body_force", False):
                self.data.xfrc_applied.assign(
                    np.asarray(data.xfrc_applied, np.float32)[None, ...]
                )
                self._body_force = bool(np.any(data.xfrc_applied))
            if self.graph is not None:
                wp.capture_launch(self.graph)
            else:
                mjw.step(self.model, self.data)
                self._audit_hands()
            data.qpos[:] = self.data.qpos.numpy()[0]
            data.qvel[:] = self.data.qvel.numpy()[0]
            if model.na:
                data.act[:] = self.data.act.numpy()[0]
            data.time = float(self.data.time.numpy()[0])
            ncon = int(self.data.nacon.numpy()[0])
            nefc = int(self.data.nefc.numpy()[0])
        self.max_contacts = max(self.max_contacts, ncon)
        self.max_constraints = max(self.max_constraints, nefc)
        if ncon > self.data.naconmax or nefc > self.data.njmax:
            raise RuntimeError(
                f"MuJoCo Warp contact or constraint buffer overflow at {data.time:.3f} s"
            )
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            raise FloatingPointError(
                f"Nonfinite MuJoCo Warp state at {data.time:.3f} s"
            )
        # The control and scoring code uses host camera, Jacobian and contact APIs.
        # This updates derived observations from the resulting Warp state without integrating.
        mujoco.mj_forward(model, data)
        self.steps += 1
        if self.steps % 10 == 0 and model.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC:
            self._sample_warp_contacts(ncon)

    def _audit_hands(self):
        if (
            self._ordered_parts
            and self.host_model.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC
        ):
            d = self.data
            wp.launch(
                count_hand_contacts,
                dim=d.naconmax,
                inputs=[
                    d.contact.geom,
                    d.contact.frame,
                    d.contact.efc_address,
                    d.efc.force,
                    d.nacon,
                    self._part_geom,
                    self._hand_geom,
                    self._hand_counts,
                    self._hand_peaks,
                    self._arm_group,
                    self._body_contact,
                    self._body_peak,
                ],
                device=self.device,
            )

    def _hand_evidence(self):
        counts = self._hand_counts.numpy()
        peaks = self._hand_peaks.numpy()
        return {
            "sample_period_steps": 1,
            "force_threshold_n": 0.001,
            "metric": f"Loaded contact-point samples from each {1000 * self.host_model.opt.timestep:g} ms solve. Includes all digits and the palm attached to wrist yaw.",
            "left_contact_seen": bool(counts[:, 0].any()),
            "parts": {
                name: {
                    "left_contact_point_samples": int(counts[i, 0]),
                    "left_peak_normal_n": float(peaks[i, 0]),
                    "right_contact_point_samples": int(counts[i, 1]),
                    "right_peak_normal_n": float(peaks[i, 1]),
                    "floor_contact_point_samples": int(counts[i, 2]),
                    "destination_shelf_contact_point_samples": int(counts[i, 3]),
                    "destination_guide_contact_point_samples": int(counts[i, 4]),
                    "upward_pocket_support_point_samples": int(counts[i, 5]),
                    "upward_pocket_support_peak_normal_n": float(peaks[i, 5]),
                }
                for i, name in enumerate(self._ordered_parts)
            },
        }

    def _sample_warp_contacts(self, count, snapshot=None):
        # Use the *device solver's* normal force to independently corroborate the
        # hand contact and shelf support reconstructed by host sensor queries.
        if snapshot is None:
            snapshot = (
                self.data.contact.geom.numpy(),
                self.data.contact.efc_address.numpy(),
                self.data.efc.force.numpy(),
            )
        ids, addresses, forces_2d = snapshot
        geoms = ids[:count]
        rows = addresses[:count, 0]
        forces = forces_2d[0]
        workpieces = {
            name: {"pads": set(), "destination_support": False, "floor_contact": False}
            for name in self.workpiece_names
        }
        for (a, b), row in zip(geoms, rows):
            if row < 0 or row >= len(forces) or forces[row] <= 0.001:
                continue
            for workpiece, neighbour in ((a, b), (b, a)):
                name = self.body_names[workpiece]
                if name not in workpieces:
                    continue
                sample = workpieces[name]
                other = self.geom_names[neighbour]
                if other.startswith("pad_"):
                    sample["pads"].add(other)
                sample["destination_support"] |= other.startswith(
                    "target_"
                ) and other.endswith("_shelf")
                sample["floor_contact"] |= other == "floor"
            for robot, fixture in ((a, b), (b, a)):
                target = self.geom_names[fixture]
                if (
                    self.body_names[robot] not in ("world", "part")
                    and int(self.host_model.geom_contype[robot]) & 17
                    and target.startswith(("source_", "target_"))
                ):
                    key = self.body_names[robot] + "/" + target
                    self.fixture_peaks[key] = max(
                        self.fixture_peaks.get(key, 0.0), float(forces[row])
                    )
        self.contact_samples += 1
        for name, sample in workpieces.items():
            pads = sample["pads"]
            bilateral = "pad_thumb" in pads and bool(pads & {"pad_middle", "pad_index"})
            totals = self.workpiece_counts[name]
            totals["bilateral"] += int(bilateral)
            totals["shelf"] += int(sample["destination_support"])
            totals["floor"] += int(sample["floor_contact"])
            sample["pads"] = sorted(pads)
        self.workpiece_final = workpieces
        if "part" in workpieces:
            self.bilateral_samples = self.workpiece_counts["part"]["bilateral"]
            self.destination_support_samples = self.workpiece_counts["part"]["shelf"]
            self.ground_hit_samples = self.workpiece_counts["part"]["floor"]
            self.final_contacts = workpieces["part"]

    def evidence(self):
        return {
            "backend": "mujoco_warp.step",
            "device": str(self.device),
            "device_name": self.device.name,
            "mujoco": mujoco.__version__,
            "mujoco_warp": version("mujoco-warp"),
            "warp": version("warp-lang"),
            "graph_capture": self.graph is not None
            or getattr(self, "cycle_graph", None) is not None,
            "steps": self.steps,
            "max_contacts": self.max_contacts,
            "max_constraints": self.max_constraints,
            "hand_contact_audit": self._hand_evidence(),
            "self_contact_audit": {
                "sample_period_steps": 1,
                "groups": {
                    label: {"point_samples": int(c), "peak_normal_n": float(f)}
                    for label, c, f in zip(
                        (
                            "left_arm_to_trunk_or_hip",
                            "right_arm_to_trunk_or_hip",
                            "left_to_right_arm",
                        ),
                        self._body_contact.numpy(),
                        self._body_peak.numpy(),
                    )
                },
            },
            "physical_contact_audit": {
                "sample_period_steps": 10,
                "samples": self.contact_samples,
                "bilateral_pinch_samples": self.bilateral_samples,
                "destination_support_samples": self.destination_support_samples,
                "part_floor_contact_samples": self.ground_hit_samples,
                "final": self.final_contacts,
                "robot_fixture_peak_normal_n": self.fixture_peaks,
                "per_workpiece_samples": self.workpiece_counts,
                "final_contacts_per_workpiece": self.workpiece_final,
            },
            "wall_seconds": round(time.perf_counter() - self.wall_start, 3),
        }


def contact_check(path, device):
    """Cross-check gravity, impact and motor work before using the humanoid scene."""
    import json
    from pathlib import Path

    model = mujoco.MjModel.from_xml_string(
        '<mujoco><option timestep=".002" solver="Newton"/><worldbody>'
        '<geom type="plane" size="2 2 .1"/><body pos="0 0 .15"><freejoint/>'
        '<geom type="sphere" size=".035" mass=".2"/></body><body pos=".3 0 .4">'
        '<joint name="hinge" type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 .18 0 0" size=".02"/>'
        '</body></worldbody><actuator><motor joint="hinge"/></actuator></mujoco>'
    )
    native, device_state = mujoco.MjData(model), mujoco.MjData(model)
    backend = WarpStepper(model, device_state, device=device, nconmax=16, njmax=32)
    history = []
    for i in range(200):
        native.ctrl[0] = device_state.ctrl[0] = 0.1
        mujoco.mj_step(model, native)
        backend(model, device_state)
        history.append((native.qpos.copy(), device_state.qpos.copy()))
    max_error = float(max(np.max(abs(a - b)) for a, b in history))
    result = {
        **backend.evidence(),
        "sim_seconds": device_state.time,
        "rest_height_m": float(device_state.qpos[2]),
        "cpu_reference_max_coordinate_error": max_error,
        "pass": 0.034 < device_state.qpos[2] < 0.036 and max_error < 0.0005,
    }
    Path(path).parent.mkdir(exist_ok=True, parents=True)
    Path(path).write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)
    if not result["pass"]:
        raise SystemExit(1)


if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser()
    p.add_argument("--device", default="cuda:0")
    p.add_argument("--out", required=True)
    a = p.parse_args()
    contact_check(a.out, a.device)
