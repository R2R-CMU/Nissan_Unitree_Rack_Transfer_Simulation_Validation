"""Frozen code-as-policy task and headless MuJoCo workstation; no hardware transport."""

import math

import mujoco
import numpy as np

from .physics.industrial_cell import AISLE_X
from .physics.scene import (
    HOME_BASE_Y,
    PART_TYPES,
    PARTS,
    RACK_X,
    SHELF_Z,
    model_for,
    register_part,
    slot_y,
)
from .physics.vision import observe, observe_front, observed_in_hand

__all__ = ["FAULTS", "PART_TYPES", "KittingSim", "register_part"]

FAULTS = ("missed_grasp", "drop", "misplacement", "persistent_miss")
TOP_DOCK_X = -0.05
TOP_WRIST_PITCH = 17.0
TERMINAL = {"completed", "needs_operator", "failed", "stopped", "estopped"}


def smooth(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def yaw_of(mat):
    return float(math.atan2(mat[1, 0], mat[0, 0]))


def rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class KittingSim:
    """One commissioning trial with a known order, independent observations and physics.

    Base translation is an actuated carriage approximation. Part transfer itself
    is free-body rigid-contact physics: no weld, attachment or object teleport.
    """

    def __init__(
        self,
        seed=0,
        part_type="air_duct",
        fault=None,
        source_slot=0,
        target_slot=0,
        stock=(),
        initial_pose=None,
        model_factory=None,
        workcell="industrial",
    ):
        if part_type not in PARTS:
            raise ValueError(f"Unknown part type: {part_type}")
        if fault not in (None, "none", *FAULTS):
            raise ValueError(f"Unknown fault: {fault}")
        if not all(
            isinstance(x, (int, np.integer)) and 0 <= x < 3
            for x in (source_slot, target_slot)
        ):
            raise ValueError("Slots must be 0, 1 or 2")
        if workcell not in ("bench", "industrial", "open_tote"):
            raise ValueError("Unknown workcell")
        self.workcell = workcell
        self.seed = int(seed)
        self.part_type = part_type
        self.fault = None if fault == "none" else fault
        self.source_slot = source_slot
        self.target_slot = target_slot
        self._stock = tuple(dict(item) for item in stock)
        layout = tuple(
            (item["rack"], item["slot"], item["part_type"]) for item in self._stock
        )
        occupied = {("source", source_slot), ("target", target_slot)}
        for rack, slot, typ in layout:
            if (
                rack not in ("source", "target")
                or typ not in PARTS
                or not isinstance(slot, (int, np.integer))
                or not 0 <= slot < 3
            ):
                raise ValueError("Unknown stock type or rack location")
            if (rack, slot) in occupied:
                raise ValueError(
                    "A stock item occupies the active source, target or another stock slot"
                )
            occupied.add((rack, slot))
        self.model = (
            model_for(part_type, layout, workcell=workcell)
            if model_factory is None
            else model_factory(part_type, layout)
        )
        self.data = mujoco.MjData(self.model)
        self.kin = mujoco.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.rng = np.random.default_rng(self.seed)
        self.status = "ready"
        self.phase = "ready"
        self.events = []
        self.attempt = 0
        self.retries = 0
        self.drops = 0
        self.interventions = 0
        self.observed_pose = None
        self.observed_at_pick = None
        self.placement_error_m = None
        self._renderer = None
        self._render_dims = None
        self._faults = 0
        self._visual = mujoco.MjvOption()
        self._visual.geomgroup[3] = 1
        self._visual.geomgroup[4] = 1
        self._low_contact = 0.0
        self._brake_until = None
        self._grasp_brake = None
        self.source_xyz = np.array(
            [
                RACK_X,
                slot_y(source_slot, False, self.workcell),
                SHELF_Z + PARTS[part_type]["half"][2],
            ]
        )
        self.target_xyz = np.array(
            [RACK_X, slot_y(target_slot, True, self.workcell), self.source_xyz[2]]
        )
        self.arm_names = [
            self.model.joint(i).name
            for i in range(self.model.njnt)
            if self.model.joint(i).name.startswith(
                ("right_shoulder", "right_elbow", "right_wrist")
            )
        ]
        self.fingers = [
            self.model.joint(i).name
            for i in range(self.model.njnt)
            if self.model.joint(i).name.startswith("right_hand")
        ]
        self.arm_q = np.array([self.model.joint(n).qposadr[0] for n in self.arm_names])
        self.arm_d = np.array([self.model.joint(n).dofadr[0] for n in self.arm_names])
        self.arm_act = np.array([self.model.actuator(n).id for n in self.arm_names])
        self.fing_q = np.array([self.model.joint(n).qposadr[0] for n in self.fingers])
        self.fing_d = np.array([self.model.joint(n).dofadr[0] for n in self.fingers])
        self.fing_act = np.array([self.model.actuator(n).id for n in self.fingers])
        self.base_q = int(self.model.joint("base_y").qposadr[0])
        self.base_d = int(self.model.joint("base_y").dofadr[0])
        self.base_a = self.model.actuator("base_y").id
        self.dock_a = None
        if workcell != "bench":
            self.dock_q = self.model.joint("base_x").qposadr[0]
            self.dock_d = self.model.joint("base_x").dofadr[0]
            self.dock_a = self.model.actuator("base_x").id
            self.data.qpos[self.dock_q] = AISLE_X
            self.data.ctrl[self.dock_a] = AISLE_X
        self.part_q = int(self.model.joint("part_free").qposadr[0])
        self.part_d = int(self.model.joint("part_free").dofadr[0])
        self.part_body = self.model.body("part").id
        self.part_geoms = {
            i
            for i in range(self.model.ngeom)
            if self.model.geom_bodyid[i] == self.part_body
        }
        self.pad_ids = {
            self.model.geom("pad_" + f).id: f for f in ("thumb", "index", "middle")
        }
        self.guard_ids = {
            self.model.geom(n).id
            for n in ("guard_right_wrist_yaw_link", "guard_right_elbow_link")
        }
        self.tool_id = self.model.site("grasp_center").id
        self.limits = np.array([self.model.joint(n).range for n in self.arm_names])
        self.data.qpos[self.base_q] = HOME_BASE_Y
        self.data.ctrl[self.base_a] = HOME_BASE_Y
        self.data.qpos[self.part_q : self.part_q + 3] = (
            self.source_xyz
            + self.rng.uniform([-0.012, -0.018, 0.0], [0.012, 0.018, 0.0001])
        )
        yaw = self.rng.uniform(-0.15, 0.15)
        self.data.qpos[self.part_q + 3 : self.part_q + 7] = [
            math.cos(yaw / 2),
            0,
            0,
            math.sin(yaw / 2),
        ]
        if initial_pose is not None:
            self._pose_from_record(self.part_q, initial_pose)
        for i, item in enumerate(self._stock):
            self._pose_from_record(self.model.joint(f"stock_{i}_free").qposadr[0], item)
        mujoco.mj_forward(self.model, self.data)
        self._finger_open = np.zeros(len(self.fingers))
        angle = {
            "thumb_0": 0.0,
            "thumb_1": -1.00,
            "thumb_2": -1.25,
            "index_0": 0.99,
            "index_1": 1.0,
            "middle_0": 0.99,
            "middle_1": 1.0,
        }
        self._finger_shut = np.array(
            [
                angle[n.removeprefix("right_hand_").removesuffix("_joint")]
                for n in self.fingers
            ]
        )
        self._home_relative = np.array([0.285, -0.14, 1.115])
        if workcell != "bench":
            self._home_relative[0] += AISLE_X
        home = self._ik(self._home_relative + [0, HOME_BASE_Y, 0], 0.0)
        self.data.qpos[self.arm_q] = home
        self.data.ctrl[self.arm_act] = home
        for _ in range(35):
            mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.initial_part_xyz = self.data.xpos[self.part_body].copy()
        self._clock0 = self.data.time
        self._run_start = None
        self._run_end = None
        self._phase_elapsed = 0.0
        self._phase_duration = 0.0

    def slot_center(self, rack, slot, part_type):
        return [
            RACK_X,
            slot_y(slot, rack == "target", self.workcell),
            SHELF_Z + PARTS[part_type]["half"][2],
        ]

    def _observe(self, slot, target=False):
        if self.workcell == "open_tote" and not target:
            pose = observed_in_hand(
                self.model,
                self.data,
                self.part_type,
                np.array(self.slot_center("source", slot, self.part_type)),
            )
            if pose is None:
                return None
            origin, orientation = pose
            return {
                "xyz": origin.tolist(),
                "yaw": yaw_of(orientation),
                "sensor": "tote_top_rgbd_raycast",
                "pixels": None,
            }
        detector = observe_front if self.workcell != "bench" else observe
        return detector(self.model, self.data, self.part_type, slot, target)

    def _pose_from_record(self, qadr, item):
        if "xyz" in item:
            xyz = np.asarray(item["xyz"], dtype=float)
            if xyz.shape != (3,) or not np.isfinite(xyz).all():
                raise ValueError("Invalid stock position")
            self.data.qpos[qadr : qadr + 3] = xyz
        if "quat" in item or "yaw" in item:
            yaw = item.get("yaw", 0.0)
            quat = np.asarray(
                item.get("quat", [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]),
                dtype=float,
            )
            if (
                quat.shape != (4,)
                or not np.isfinite(quat).all()
                or np.linalg.norm(quat) < 1e-7
            ):
                raise ValueError("Invalid stock orientation")
            self.data.qpos[qadr + 3 : qadr + 7] = quat / np.linalg.norm(quat)

    def stock_state(self):
        """Read the live poses of passive parts, including any displacement."""
        out = []
        for i, item in enumerate(self._stock):
            body = self.data.body(f"stock_{i}")
            out.append(
                {
                    "rack": item["rack"],
                    "slot": item["slot"],
                    "part_type": item["part_type"],
                    "xyz": body.xpos.tolist(),
                    "quat": body.xquat.tolist(),
                }
            )
        return out

    @property
    def sim_time(self):
        return float(self.data.time - self._clock0)

    def event(self, type, **fields):
        self.events.append(
            {
                "id": len(self.events) + 1,
                "time": round(self.sim_time, 5),
                "type": type,
                **fields,
            }
        )

    def _ik(self, xyz, yaw, seed_q=None):
        k = self.kin
        k.qpos[:] = self.data.qpos
        q = k.qpos[self.arm_q].copy() if seed_q is None else seed_q.copy()
        target = rz(yaw) if np.ndim(yaw) == 0 else yaw
        jpos = np.empty((3, self.model.nv))
        jrot = np.empty_like(jpos)
        for _ in range(45):
            k.qpos[self.arm_q] = q
            mujoco.mj_kinematics(self.model, k)
            mujoco.mj_comPos(self.model, k)
            rot = k.site_xmat[self.tool_id].reshape(3, 3)
            delta = xyz - k.site_xpos[self.tool_id]
            omega = np.cross(rot.T, target.T).sum(axis=0) * 0.5
            if np.linalg.norm(delta) < 0.0006 and np.linalg.norm(omega) < 0.01:
                break
            mujoco.mj_jacSite(self.model, k, jpos, jrot, self.tool_id)
            jac = np.vstack((jpos[:, self.arm_d], 0.24 * jrot[:, self.arm_d]))
            err = np.r_[delta, 0.24 * omega]
            dq = jac.T @ np.linalg.solve(jac @ jac.T + 0.00015 * np.eye(6), err)
            q = np.clip(
                q + np.clip(dq, -0.16, 0.16),
                self.limits[:, 0] + 0.002,
                self.limits[:, 1] - 0.002,
            )
        return q

    def _contacts(self):
        pads = set()
        unsafe = False
        for c in self.data.contact[: self.data.ncon]:
            a, b = int(c.geom1), int(c.geom2)
            if c.dist > 0.0005:
                continue
            if a in self.part_geoms and b in self.pad_ids:
                pads.add(self.pad_ids[b])
            if b in self.part_geoms and a in self.pad_ids:
                pads.add(self.pad_ids[a])
            if a in self.guard_ids or b in self.guard_ids:
                unsafe = True
        return pads, unsafe

    def _bilateral(self):
        pads, _ = self._contacts()
        return "thumb" in pads and ("index" in pads or "middle" in pads)

    def _set(
        self, phase, duration, point=None, yaw=None, base=None, fingers=None, dock=None
    ):
        self.phase = phase
        self._phase_elapsed = 0.0
        self._phase_duration = duration
        self._q0 = self.data.ctrl.copy()
        self._q1 = self._q0.copy()
        self._arm_path = None
        if dock is not None:
            self._q1[self.dock_a] = dock
        if point is not None:
            goal = np.array(point, dtype=float)
            if dock is not None:
                goal[0] -= dock - self.data.qpos[self.dock_q]
            start = self.data.site_xpos[self.tool_id].copy()
            start_rotation = self.data.site_xmat[self.tool_id].reshape(3, 3)
            end_yaw = self._yaw if yaw is None else yaw
            end_rotation = rz(end_yaw) if np.ndim(end_yaw) == 0 else end_yaw
            qstart = np.empty(4)
            qend = np.empty(4)
            mujoco.mju_mat2Quat(qstart, start_rotation.ravel())
            mujoco.mju_mat2Quat(qend, end_rotation.ravel())
            if qstart @ qend < 0:
                qend *= -1
            q = self._q0[self.arm_act].copy()
            path = [q]
            # Joint-space interpolation bows into rack dividers. Short Cartesian
            # via points keep the wrist on the vertical approach/withdrawal line.
            distance = np.linalg.norm(goal - start)
            for f in np.linspace(0.0, 1.0, max(3, int(np.ceil(distance / 0.018)) + 1))[
                1:
            ]:
                blend = (1 - f) * qstart + f * qend
                mat = np.empty(9)
                mujoco.mju_quat2Mat(mat, blend / np.linalg.norm(blend))
                q = self._ik(start + (goal - start) * f, mat.reshape(3, 3), q)
                path.append(q)
            self._arm_path = np.array(path)
            self._q1[self.arm_act] = q
        if base is not None:
            self._q1[self.base_a] = base
        if fingers is not None:
            self._q1[self.fing_act] = fingers
        self.event("phase_changed", phase=phase)

    def _hold(self):
        self.data.ctrl[self.arm_act] = self.data.qpos[self.arm_q]
        self.data.ctrl[self.base_a] = self.data.qpos[self.base_q]
        if self.dock_a is not None:
            self.data.ctrl[self.dock_a] = self.data.qpos[self.dock_q]
        self._grasp_brake = None
        if self._bilateral():
            position = self.data.qpos[self.fing_q].copy()
            gain = self.model.actuator_gainprm[self.fing_act, 0]
            force_limit = np.array(
                [
                    self.model.jnt_actfrcrange[self.model.joint(n).id]
                    for n in self.fingers
                ]
            )
            measured = np.clip(
                self.data.actuator_force[self.fing_act],
                force_limit[:, 0],
                force_limit[:, 1],
            )
            self._grasp_brake = (position, position + measured / gain)
        else:
            self.data.ctrl[self.fing_act] = self.data.qpos[self.fing_q]
        self._brake_until = self.sim_time + 0.40

    def command(self, command):
        self.event("command", command=command)
        if command == "start" and self.status == "ready":
            self.status = "running"
            self._run_start = self.sim_time
            self._yaw = 0.0
            self._set(
                "navigate_source",
                2.4,
                base=slot_y(self.source_slot, False, self.workcell) + 0.145,
            )
        elif command == "pause" and self.status == "running":
            self.status = "paused"
            self._pre_pause = self.data.ctrl.copy()
            self._hold()
        elif command == "resume" and self.status == "paused":
            self.status = "running"
            self.data.ctrl[:] = self._pre_pause
        elif command in ("stop", "estop") and self.status not in TERMINAL:
            self.status = "estopped" if command == "estop" else "stopped"
            self._hold()
            self._run_end = self.sim_time
            self.event("motion_stop", kind=self.status)
        else:
            raise ValueError(f"Cannot {command} while {self.status}")
        return self.snapshot()

    def _fault(self, what):
        self._faults += 1
        self.event("fault_injected", fault=what)

    def _intervene(self, reason):
        self._run_end = self.sim_time
        self.interventions += 1
        self.status = "needs_operator"
        self.event("operator_requested", reason=reason)
        self._hold()

    def _recover_grasp(self):
        self.event("fault_detected", reason="grasp_not_secure")
        if self.retries >= 1:
            self._intervene("grasp retry limit")
            return
        self.retries += 1
        self.event("retry_started", reason="grasp_not_secure")
        if self.workcell == "open_tote":
            self._set(
                "lift_empty_hand",
                0.92,
                point=self._pick + [0, 0, 0.184],
                fingers=self._finger_open,
            )
        elif self.workcell != "bench":
            self._set(
                "withdraw_miss",
                1.7,
                point=self._pick + [AISLE_X - 0.025, 0, 0],
                dock=AISLE_X,
                fingers=self._finger_open,
            )
        else:
            self._set(
                "reobserve",
                0.90,
                point=self._home_relative + [0, self.data.qpos[self.base_q], 0],
                yaw=0.0,
                fingers=self._finger_open,
            )

    def _locate(self):
        ob = self._observe(self.source_slot)
        if ob is None:
            self.event("fault_detected", reason="source_part_not_observed")
            self._intervene("source part not observed")
            return
        self.observed_pose = ob
        self.observed_at_pick = ob
        self._pick = np.array(ob["xyz"])
        self._yaw = ob["yaw"]
        self.attempt += 1
        self.event("source_observed", xyz=ob["xyz"], yaw=ob["yaw"], pixels=ob["pixels"])
        self.event("grasp_attempt", attempt=self.attempt)
        if self.workcell != "bench":
            self._pick += rz(self._yaw) @ np.array([0.023, -0.008, 0.0])
            if self.workcell == "open_tote":
                a = np.deg2rad(TOP_WRIST_PITCH)
                self._yaw = rz(self._yaw) @ np.array(
                    [
                        [np.cos(a), 0.0, np.sin(a)],
                        [0.0, 1.0, 0.0],
                        [-np.sin(a), 0.0, np.cos(a)],
                    ]
                )
        if self.fault == "persistent_miss" or (
            self.fault == "missed_grasp" and self._faults == 0
        ):
            self._fault(self.fault)
        if self.workcell != "bench":
            self._set(
                "approach",
                0.9,
                point=self._pick
                + [
                    AISLE_X - 0.025,
                    0,
                    0.184 if self.workcell == "open_tote" else 0.054,
                ],
                fingers=self._finger_open,
            )
        else:
            self._set(
                "approach",
                0.9,
                point=self._pick + [0, 0, 0.155],
                fingers=self._finger_open,
            )

    def _inspect_grasp(self):
        tool = self.data.site_xpos[self.tool_id].copy()
        frame = self.data.site_xmat[self.tool_id].reshape(3, 3)
        pose = observed_in_hand(self.model, self.data, self.part_type, tool)
        if pose is None:
            self.event("fault_detected", reason="in_hand_pose_missing")
            self._intervene("carried part orientation could not be measured")
            return False
        origin, orientation = pose
        self._deposit_frame = orientation.T @ frame
        self._tool_offset = -self._deposit_frame @ (frame.T @ (origin - tool))
        self.event(
            "in_hand_observed",
            xyz=origin.tolist(),
            tool_offset_m=self._tool_offset.tolist(),
        )
        return True

    def _next(self):
        phase = self.phase
        if phase in ("navigate_source", "reobserve"):
            self._locate()
        elif phase == "lift_empty_hand":
            self._set(
                "withdraw_miss",
                1.7,
                point=self._pick + [AISLE_X - 0.025, 0, 0.184],
                dock=AISLE_X,
            )
        elif phase == "withdraw_miss":
            self._set(
                "reobserve",
                0.75,
                point=self._home_relative + [0, self.data.qpos[self.base_q], 0],
                yaw=0.0,
            )
        elif phase == "approach":
            if self.workcell != "bench":
                self._set(
                    "enter_source",
                    1.75,
                    point=self._pick
                    + [0, 0, 0.184 if self.workcell == "open_tote" else 0.054],
                    dock=TOP_DOCK_X if self.workcell == "open_tote" else 0.0,
                )
            else:
                self._set("reach", 0.9, point=self._pick)
        elif phase == "enter_source":
            self._set(
                "reach", 1.0 if self.workcell == "open_tote" else 0.54, point=self._pick
            )
        elif phase == "reach":
            # Simulate a missed close command on one (or all) attempts. Contact
            # sensing is independent of this perturbation and must find the miss.
            missed = self.fault == "persistent_miss" or (
                self.fault == "missed_grasp" and self.attempt == 1
            )
            self._set(
                "close_hand",
                0.72,
                fingers=self._finger_open if missed else self._finger_shut,
            )
        elif phase == "close_hand":
            if not self._bilateral():
                self._recover_grasp()
                return
            self.event("grasp_verified")
            self._low_contact = 0.0
            if self.workcell == "open_tote":
                self._set("lift_from_tote", 1.38, point=self._pick + [0, 0, 0.183])
            elif self.workcell != "bench":
                self._set("unseat", 0.5, point=self._pick + [0, 0, 0.039])
            else:
                self._set("lift", 0.85, point=self._pick + [0, 0, 0.17])
        elif phase in ("unseat", "lift_from_tote"):
            height = 0.183 if self.workcell == "open_tote" else 0.039
            self._source_clear_x = (
                AISLE_X - 0.150 if self.workcell == "open_tote" else AISLE_X
            )
            self._set(
                "retract_source",
                2.3 if self.workcell == "open_tote" else 1.7,
                point=self._pick + [self._source_clear_x - 0.018, 0, height],
                dock=self._source_clear_x,
            )
        elif phase == "retract_source":
            self._set(
                "lift_clear",
                0.8,
                point=self._pick + [self._source_clear_x - 0.018, 0, 0.153],
            )
        elif phase in ("lift", "lift_clear"):
            self._place = self.target_xyz.copy()
            if self.fault == "misplacement":
                # Corrupt the destination command once; keep the original order
                # independent for post-release verification. Use an empty slot.
                occupied = {
                    item["slot"] for item in self._stock if item["rack"] == "target"
                }
                choices = [
                    i for i in range(3) if i != self.target_slot and i not in occupied
                ]
                wrong_y = (
                    slot_y(
                        min(choices, key=lambda i: abs(i - self.target_slot)),
                        True,
                        self.workcell,
                    )
                    if choices
                    else slot_y(self.source_slot, False, self.workcell)
                )
                self._place[1] = wrong_y
                self._fault(self.fault)
            self._set(
                "carry",
                5.4 if self.workcell != "bench" else 3.5,
                base=self._place[1] + 0.145,
            )
        elif phase == "carry":
            if self.workcell != "bench":
                if not self._inspect_grasp():
                    return
                self._intended_place = self._place.copy()
                self._place += self._tool_offset
                profile = PARTS[self.part_type].get("profile", self.part_type)
                self._long_insertion = profile == "ribbed_cover" or (
                    self.workcell == "industrial" and profile == "sill_trim"
                )
                self._entry_height = 0.060 if self._long_insertion else 0.043
                self._entry_iterations = 0
                self._set(
                    "preplace",
                    1.365 if self._long_insertion else 1.05,
                    point=self._place + [AISLE_X - 0.018, 0, self._entry_height],
                    yaw=self._deposit_frame,
                    dock=AISLE_X if self.workcell == "open_tote" else None,
                )
            else:
                self._set("preplace", 0.75, point=self._place + [0, 0, 0.155], yaw=0.0)
        elif phase in ("preplace", "align_at_entry"):
            if self.workcell != "bench":
                if self._long_insertion and self._entry_iterations < 3:
                    tool = self.data.site_xpos[self.tool_id].copy()
                    pose = observed_in_hand(self.model, self.data, self.part_type, tool)
                    if pose is not None:
                        origin, orientation = pose
                        angle = math.degrees(
                            math.acos(np.clip((orientation.trace() - 1) / 2, -1, 1))
                        )
                        entry = self._intended_place + np.array(
                            [AISLE_X - 0.018, 0, self._entry_height]
                        )
                        if angle > 3.0 or np.linalg.norm(origin - entry) > 0.004:
                            frame = self.data.site_xmat[self.tool_id].reshape(3, 3)
                            self._deposit_frame = orientation.T @ frame
                            self._tool_offset = -self._deposit_frame @ (
                                frame.T @ (origin - tool)
                            )
                            self._place = self._intended_place + self._tool_offset
                            self._entry_iterations += 1
                            self.event(
                                "entry_alignment",
                                angle_deg=angle,
                                attempt=self._entry_iterations,
                            )
                            self._set(
                                "align_at_entry",
                                0.82,
                                point=entry + self._tool_offset,
                                yaw=self._deposit_frame,
                            )
                            return
                self._set(
                    "insert_target",
                    2.275 if self._long_insertion else 1.75,
                    point=self._place + [0, 0, self._entry_height],
                    dock=0.0,
                    yaw=self._deposit_frame,
                )
            else:
                self._set("place", 0.85, point=self._place + [0, 0, 0.004], yaw=0.0)
        elif phase == "insert_target":
            self._set(
                "place",
                0.55,
                point=self._place + [0, 0, 0.002],
                yaw=self._deposit_frame,
            )
        elif phase == "place":
            if self.workcell != "bench":
                self._set(
                    "release",
                    0.72,
                    point=self._place + [-0.032, 0, 0.001],
                    yaw=self._deposit_frame,
                    fingers=self._finger_open,
                )
            else:
                self._set("release", 0.55, fingers=self._finger_open)
            self.event("release")
        elif phase == "release" and self.workcell != "bench":
            self._set(
                "clear_grasp_boss",
                0.55,
                point=self._place + [-0.032, -0.040, 0.050],
                yaw=self._deposit_frame,
            )
        elif phase == "clear_grasp_boss":
            self._set(
                "retract_target",
                1.65,
                point=self._place + [AISLE_X - 0.040, -0.040, 0.050],
                dock=AISLE_X,
                yaw=self._deposit_frame,
            )
        elif phase in ("release", "retract_target"):
            self._set(
                "clear_fixture",
                0.8,
                point=self._home_relative + [0, self.data.qpos[self.base_q], 0],
                yaw=0.0,
            )
        elif phase == "clear_fixture":
            self._verification_samples = []
            self._set("verify_placement", 0.3)
        elif phase == "verify_placement":
            ob = self._observe(self.target_slot, True)
            self.observed_pose = ob
            self.placement_error_m = (
                float(np.linalg.norm(np.array(ob["xyz"]) - self.target_xyz))
                if ob
                else None
            )
            if self.workcell != "bench":
                self._verification_samples.append(np.array(ob["xyz"]) if ob else None)
                current = self._verification_samples[-1]
                previous = (
                    self._verification_samples[-2]
                    if len(self._verification_samples) > 1
                    else None
                )
                stationary = (
                    current is not None
                    and previous is not None
                    and np.linalg.norm(current - previous) < 0.003
                )
                if not stationary and len(self._verification_samples) < 7:
                    self._set("verify_placement", 0.22)
                    return
            else:
                stationary = True
            if ob is None or self.placement_error_m > 0.05 or not stationary:
                self.event("fault_detected", reason="misplaced_or_missing_part")
                self._intervene("target placement not verified")
                return
            self.event(
                "placement_verified", error_m=self.placement_error_m, xyz=ob["xyz"]
            )
            self._set(
                "return_home",
                4.9 if self.workcell != "bench" else 2.8,
                base=HOME_BASE_Y,
            )
        elif phase == "return_home":
            self.status = self.phase = "completed"
            self._run_end = self.sim_time
            self.event("completed")

    def step(self, seconds=0.1):
        if not math.isfinite(seconds) or seconds < 0 or seconds > 60:
            raise ValueError("step duration must be 0..60 seconds")
        for _ in range(round(seconds / self.dt)):
            if self.status == "running":
                self._phase_elapsed += self.dt
                w = smooth(self._phase_elapsed / (self._phase_duration * 0.85))
                self.data.ctrl[:] = self._q0 + (self._q1 - self._q0) * w
                if self._arm_path is not None:
                    cursor = w * (len(self._arm_path) - 1)
                    i = min(int(cursor), len(self._arm_path) - 2)
                    self.data.ctrl[self.arm_act] = self._arm_path[i] + (cursor - i) * (
                        self._arm_path[i + 1] - self._arm_path[i]
                    )
                if (
                    self.phase == "carry"
                    and self.fault == "drop"
                    and self._phase_elapsed >= 0.75
                ):
                    if self._faults == 0:
                        self._fault("drop")
                    self.data.ctrl[self.fing_act] = self._finger_open
            elif self._brake_until is not None and self.sim_time <= self._brake_until:
                # Velocity braking through the existing PD drives. Follow the
                # decelerating axes before latching their final hold positions;
                # retain finger pressure on a carried load.
                self.data.ctrl[self.base_a] = self.data.qpos[self.base_q]
                if self.dock_a is not None:
                    self.data.ctrl[self.dock_a] = self.data.qpos[self.dock_q]
            if self.status != "running" and self._grasp_brake is not None:
                # Hold the contact preload measured at the stop. Regulating
                # finger deflection arrests creep without releasing the load.
                lock, target = self._grasp_brake
                self.data.ctrl[self.fing_act] = (
                    target
                    + 5.0 * (lock - self.data.qpos[self.fing_q])
                    - 0.12 * self.data.qvel[self.fing_d]
                )
            mujoco.mj_step(self.model, self.data)
            if self.status != "running":
                continue
            pads, unsafe = self._contacts()
            if unsafe:
                self.event("fault_detected", reason="fixture_collision")
                self._intervene("wrist/arm collision")
                continue
            if self.phase in (
                "lift_from_tote",
                "unseat",
                "retract_source",
                "lift_clear",
                "lift",
                "carry",
                "preplace",
                "insert_target",
                "place",
            ):
                self._low_contact = (
                    0
                    if ("thumb" in pads and ("middle" in pads or "index" in pads))
                    else self._low_contact + self.dt
                )
                if self._low_contact > 0.10:
                    self.drops += 1
                    self.event("fault_detected", reason="lost_grasp")
                    self._intervene("grasp lost during transfer")
                    continue
            if self._phase_elapsed + 1e-8 >= self._phase_duration:
                self._next()
        return self.snapshot()

    def truth(self):
        return {
            "part_xyz": self.data.xpos[self.part_body].tolist(),
            "part_quat": self.data.xquat[self.part_body].tolist(),
            "part_yaw": yaw_of(self.data.xmat[self.part_body].reshape(3, 3)),
            "part_speed": float(
                np.linalg.norm(self.data.qvel[self.part_d : self.part_d + 3])
            ),
            "arm_joint_speed": float(np.max(np.abs(self.data.qvel[self.arm_d]))),
            "base_speed": math.hypot(
                float(self.data.qvel[self.base_d]),
                float(self.data.qvel[self.dock_d]) if self.dock_a is not None else 0.0,
            ),
            "source_xyz": self.source_xyz.tolist(),
            "target_xyz": self.target_xyz.tolist(),
            "gripper_contact": self._bilateral(),
            "released": not self._contacts()[0],
            "part_joint_qpos": self.part_q,
            "part_joint_dof": self.part_d,
        }

    def snapshot(self):
        t = self.truth()
        return {
            "status": self.status,
            "phase": self.phase,
            "sim_time": round(self.sim_time, 5),
            "seed": self.seed,
            "part_type": self.part_type,
            "workcell": self.workcell,
            "source_slot": self.source_slot,
            "target_slot": self.target_slot,
            "source_xyz": t["source_xyz"],
            "target_xyz": t["target_xyz"],
            "initial_part_xyz": self.initial_part_xyz.tolist(),
            "part_xyz": t["part_xyz"],
            "part_quat": t["part_quat"],
            "stock": self.stock_state(),
            "part_yaw": t["part_yaw"],
            "tool_xyz": self.data.site_xpos[self.tool_id].tolist(),
            "base_xyz": self.data.body("pelvis").xpos.tolist(),
            "observed_pose": self.observed_pose,
            "observed_at_pick": self.observed_at_pick,
            "events": list(self.events),
            "fault": self.fault,
            "placement_error_m": self.placement_error_m,
            "gripper_contact": t["gripper_contact"],
            "attempts": self.attempt,
            "retries": self.retries,
            "drops": self.drops,
            "interventions": self.interventions,
            "cycle_time_s": 0
            if self._run_start is None
            else round(
                (self._run_end if self._run_end is not None else self.sim_time)
                - self._run_start,
                5,
            ),
        }

    def render(self, width=640, height=360, camera="overview"):
        if self._renderer is None or self._render_dims != (width, height):
            if self._renderer is not None:
                self._renderer.close()
            self._renderer = mujoco.Renderer(self.model, height=height, width=width)
            self._render_dims = (width, height)
        self._renderer.update_scene(self.data, camera=camera, scene_option=self._visual)
        return self._renderer.render().copy()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
