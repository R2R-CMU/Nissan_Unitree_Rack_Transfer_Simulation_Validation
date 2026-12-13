"""Run a complete rack order list in one persistent, contact-simulated G1 workcell."""

import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np

from . import sonic
from .solver_capacity import SOLVER_CAPACITIES, SolverCapacityError, validate_capacity

GAITS = ("unitree", "sonic", "sonic-aisle", "sonic-payload")


def run(
    output,
    count=None,
    seed=0,
    gait="unitree",
    device="cuda:0",
    navigation=True,
    models=sonic.HERE / ".sonic-models",
    orders=None,
    device_torques=False,
    units_per_family=3,
    arm_body_contact=False,
    grip_fixture="plain",
    layout="banks",
    physics_profile="standard",
    free_wrist_turn=False,
    yield_to_station=False,
    seat_feedback=False,
    grasp_feedback=False,
    fixture_set="order",
    guarded_release=False,
    pillar_clearance=False,
    nose_pocket=False,
    initial_condition=None,
    measured_dwell=False,
    finger_clearance=False,
    job_factory=None,
    solver_capacity="full",
):
    from .batch_physics import BatchJob

    validate_capacity(solver_capacity, compact_cuda=(layout == "compact" and units_per_family == 5
                      and device.startswith("cuda") and device_torques and physics_profile == "sleep-250hz"))
    out = Path(output)
    out.mkdir(parents=True, exist_ok=True)
    if (out / "summary.json").exists():
        raise FileExistsError(f"Choose a new result directory: {out}")
    job_type = BatchJob
    if layout == "compact":
        from .compact_job import CompactJob

        job_type = CompactJob
        if not arm_body_contact:
            raise ValueError(
                "The compact experiment requires enabled arm and torso contact."
            )
    extra = {}
    if seat_feedback or grasp_feedback or nose_pocket:
        if layout != "compact":
            raise ValueError("Wrist depth feedback requires the compact workcell.")
        from .compact_trials import GuidedPocketTrial

        job_type = GuidedPocketTrial
        extra = {
            "seat_feedback": seat_feedback,
            "grasp_feedback": grasp_feedback,
            "nose_pocket": nose_pocket,
        }
    if guarded_release:
        if not seat_feedback:
            raise ValueError(
                "Guarded hatch release requires the wrist seating feedback."
            )
        from .guarded_release import GuardedReleaseTrial

        job_type = GuardedReleaseTrial
    if fixture_set != "order":
        if layout != "compact":
            raise ValueError(
                "A custom receiving fixture set requires the compact workcell."
            )
        extra["fixture_set"] = fixture_set
    if job_factory is not None:
        job_type = job_factory
    batch = job_type(
        count=count,
        seed=seed,
        use_navigation=navigation,
        orders=orders,
        units_per_family=units_per_family,
        arm_body_contact=arm_body_contact,
        grip_fixture=grip_fixture,
        **extra,
    )
    batch.measured_dwell=measured_dwell
    if initial_condition is not None:
        if layout!='compact' or len(batch.orders)!=1:
            raise ValueError('Pose qualification requires one transfer on the compact rack.')
        from .pose_trials import set_start
        initial_condition=set_start(batch,*initial_condition)
    if pillar_clearance:
        if layout != "compact":
            raise ValueError("Pillar withdrawal clearance requires the upright compact receiving rack.")
        from .release_clearance import enable_pillar_clearance

        enable_pillar_clearance(batch, finger_clearance=finger_clearance)
    if free_wrist_turn:
        if layout != "compact":
            raise ValueError(
                "The free wrist turn experiment requires the compact workcell."
            )
        from .free_wrist_turn import enable_free_wrist_turn

        enable_free_wrist_turn(batch)
    if physics_profile in ("idle-stock-250hz", "sleep-250hz", "sleep-200hz"):
        if layout != "compact" or device == "native" or not device_torques:
            raise ValueError(
                "The idle-stock experiment requires the compact CUDA torque-cycle workcell."
            )
        import xml.etree.ElementTree as ET

        tree = ET.fromstring(batch.xml)
        timestep = .005 if physics_profile == "sleep-200hz" else .004
        tree.find("option").set("timestep", str(timestep))
        batch.xml = ET.tostring(tree, encoding="unicode")
        batch.model.opt.timestep = timestep
    elif physics_profile != "standard":
        raise ValueError(f"Unknown physical solver profile {physics_profile!r}.")
    start = time.perf_counter()
    scene = out / "scene.xml"
    scene.write_text(batch.xml)
    m, d = batch.model, batch.data
    backend, tracker = None, None
    if device != "native":
        if device_torques:
            from .warp_cycle import WarpTorqueCycle

            if physics_profile.startswith("sleep-"):
                from importlib.metadata import version

                from .factory_cycle import factory_engine

                if not version("mujoco-warp").startswith("4."):
                    raise ValueError("Sleeping stock requires MuJoCo Warp 4.")
                backend = factory_engine(batch, solver_capacity=solver_capacity)
            else:
                backend = WarpTorqueCycle(
                    batch,
                    device=device,
                    resting_manifolds=physics_profile == "idle-stock-250hz",
                )
        else:
            from .warp_backend import WarpStepper

            backend = WarpStepper(m, d, device=device)
        batch.step_fn = backend
    if gait != "unitree":
        from .sonic_payload import PayloadSonic
        from .sonic_rack import SonicRackLocomotion
        from .sonic_transfer import AisleSonic

        cls = {
            "sonic": SonicRackLocomotion,
            "sonic-aisle": AisleSonic,
            "sonic-payload": PayloadSonic,
        }[gait]
        tracker = cls(batch, models)

    live_start = time.perf_counter()
    times, positions, torques, phases, order_idx = [], [], [], [], []
    active_parts, source_cells, target_cells = [], [], []
    initial_inventory = batch.inventory()
    last_message = None
    released = {}
    control_frame_ms = {}

    def save_trace(destination):
        tmp = destination.with_suffix(".partial")
        with tmp.open("wb") as file:
            np.savez_compressed(
                file,
                time=times,
                qpos=positions,
                ctrl=torques,
                phase=phases,
                order_index=order_idx,
                active_part=active_parts,
                source_slot=source_cells,
                target_slot=target_cells,
            )
        tmp.replace(destination)

    next_budget_check = 0.0
    try:
        while True:
            if yield_to_station and time.monotonic() >= next_budget_check:
                from .interactive_budget import live_orders_active

                while live_orders_active():
                    time.sleep(0.3)
                next_budget_check = time.monotonic() + 0.3
            if batch.model is not m or batch.data is not d:
                raise RuntimeError(
                    "Batch replaced the physical world while processing orders"
                )
            if times and d.time < times[-1]:
                raise RuntimeError("Simulation time went backward between orders")
            times.append(d.time)
            positions.append(d.qpos.copy())
            torques.append(d.ctrl.copy())
            phases.append(batch.phase)
            order_idx.append(batch.order_index)
            active_parts.append(batch.part_name)
            if (
                layout == "compact"
                and batch.phase in ("open", "withdraw")
                and batch.part_name not in released
                and not batch._contacts()[0]
            ):
                from .compact_cell import YAW
                from .physics import rz

                local = rz(-YAW["target"]) @ d.xmat[batch.part_body].reshape(3, 3)
                difference = batch.place_rotation.T @ local
                pre_yaw = np.arctan2(
                    -batch.place_rotation[0, 1], batch.place_rotation[0, 0]
                )
                relative_roll = local @ rz(-pre_yaw)
                released[batch.part_name] = {
                    "time_s": float(d.time),
                    "phase": batch.phase,
                    "measured_roll_deg": float(
                        np.degrees(np.arctan2(relative_roll[2, 1], relative_roll[2, 2]))
                    ),
                    "angular_error_deg": float(
                        np.degrees(
                            np.arccos(
                                np.clip((np.trace(difference) - 1.0) / 2.0, -1, 1)
                            )
                        )
                    ),
                    "upright_tilt_from_horizontal_deg": float(
                        np.degrees(np.arccos(np.clip(abs(local[2, 2]), 0.0, 1.0)))
                    ),
                }
            order = batch.orders[batch.order_index]
            source_cells.append(order["source"])
            target_cells.append(order["target"])
            phase_id = (batch.order_index, batch.phase)
            if last_message and phase_id[0] != last_message[0]:
                # Keep the last complete uninterrupted prefix available to the operator
                # while the same live world continues with its next stock transfer.
                checkpoint = out / "checkpoint.json"
                temp = checkpoint.with_suffix(".partial")
                save_trace(out / "trajectory.npz")
                partial = batch.summary()
                partial["physics"] = (
                    backend.evidence()
                    if backend
                    else {"backend": "mujoco.mj_step", "device": "cpu"}
                )
                partial.update(
                    checkpoint=True,
                    gait=gait,
                    sonic_tracker_calls=tracker.tracker.calls if tracker else 0,
                    release_orientation_from_body_pose=released,
                    trajectory_sha256=hashlib.sha256(
                        (out / "trajectory.npz").read_bytes()
                    ).hexdigest(),
                )
                temp.write_text(json.dumps(partial, indent=2) + "\n")
                temp.replace(checkpoint)
            if phase_id != last_message or len(times) % 1000 == 0:
                print(
                    f"{d.time:.3f}s order {batch.order_index + 1} {batch.phase} base {d.qpos[:3].round(2)}",
                    flush=True,
                )
                last_message = phase_id
            if batch.final_evaluated:
                break
            before = time.perf_counter()
            phase = batch.phase
            batch.step()
            control_frame_ms.setdefault(phase, []).append(
                1000 * (time.perf_counter() - before)
            )
        summary = batch.summary()
    except SolverCapacityError as error:
        summary = batch.summary()
        summary.update(success=False, status="error", stop_reason="solver_capacity_exceeded", worker_error=str(error))
    finally:
        if batch.nav:
            batch.nav.close()
        trace = out / "trajectory.npz"
        save_trace(trace)
    if layout == "compact":
        summary["release_orientation_from_body_pose"] = released
    summary["inventory_at_start"] = initial_inventory
    summary["inventory_at_end"] = batch.inventory()
    for transfer in summary["transfers"]:
        transfer["gait"] = gait
    summary["physics"] = (
        backend.evidence()
        if backend
        else {"backend": "mujoco.mj_step", "device": "cpu"}
    )
    summary["controller"] = {
        "gait": gait,
        "free_space_wrist_turn": free_wrist_turn,
        "seat_feedback": getattr(batch, "seat_feedback", seat_feedback),
        "grasp_feedback": getattr(batch, "grasp_feedback", grasp_feedback),
        "receiving_fixture_set": getattr(batch, "fixture_set", fixture_set),
        "guarded_hatch_release": guarded_release,
        "pillar_release_clearance": pillar_clearance,
        "measured_dwell": measured_dwell,
        "finger_clearance": finger_clearance,
        "fitted_hatch_receiver": getattr(batch, "nose_pocket", nose_pocket),
        "sonic_model_revision": sonic.MODEL_REV if tracker else None,
        "sonic_planner_calls": tracker.plans if tracker else 0,
        "sonic_tracker_calls": tracker.tracker.calls if tracker else 0,
        "navigation": "body camera AprilTags and foot odometry"
        if navigation
        else "simulation reference pose",
        "two_height_markers": True,
        "arm_body_contact_enabled": arm_body_contact,
        "grip_fixture": grip_fixture,
    }
    if gait == "sonic-payload":
        summary["controller"].update(
            sonic_carrying_mode_updates=tracker.loaded_mode_updates,
            sonic_stationary_turn_updates=tracker.turn_in_place_updates,
        )
    if gait == "sonic-aisle":
        summary["controller"].update(
            sonic_only_updates=tracker.full_sonic_updates,
            sonic_only_bilateral_samples=tracker.loaded_sonic_bilateral_samples,
        )
    summary.update(
        solver_capacity=solver_capacity,
        wall_seconds=round(time.perf_counter() - start, 3),
        physical_solver_profile=physics_profile,
        control_frame_timing_ms={
            phase: {
                "frames": len(values),
                "mean_ms": float(np.mean(values)),
                "p95_ms": float(np.percentile(values, 95)),
                "within_20ms_fraction": float(np.mean(np.asarray(values) <= 20)),
            }
            for phase, values in control_frame_ms.items()
        },
        warm_loop_wall_seconds=time.perf_counter() - live_start,
        warm_loop_realtime_factor=float(d.time) / (time.perf_counter() - live_start),
        scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),
        trajectory_sha256=hashlib.sha256(trace.read_bytes()).hexdigest(),
    )
    if initial_condition is not None:
        summary['initial_condition']=initial_condition
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(
        json.dumps(
            {
                k: v
                for k, v in summary.items()
                if k
                in (
                    "success",
                    "status",
                    "completed_orders",
                    "wall_seconds",
                    "controller",
                )
            }
        ),
        flush=True,
    )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--count",
        type=int,
        help="Number of orders to attempt (default: every loaded unit).",
    )
    parser.add_argument(
        "--units-per-family",
        type=int,
        choices=(3, 5),
        default=3,
        help="Stock 9 or 15 individual workpieces.",
    )
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--gait", choices=GAITS, default="unitree")
    parser.add_argument(
        "--arm-body-contact",
        action="store_true",
        help="Enable real nonadjacent arm, torso and hip contacts in the robot collision model.",
    )
    parser.add_argument(
        "--grip-fixture",
        choices=("plain", "keyed"),
        default="plain",
        help="Test the packing proxy with optional 4 gram physical side stops on its grasp boss.",
    )
    parser.add_argument("--layout", choices=("banks", "compact"), default="banks")
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--solver-capacity", choices=SOLVER_CAPACITIES, default="full",
                        help="GPU storage reservation for the compact, 15-part, 250 Hz workcell.")
    parser.add_argument("--free-wrist-turn", action="store_true")
    parser.add_argument("--seat-feedback", action="store_true")
    parser.add_argument("--grasp-feedback", action="store_true")
    parser.add_argument("--measured-dwell", action="store_true",
                        help="Begin the next motion once the wrist reaches its target within 12 mm.")
    parser.add_argument("--guarded-release", action="store_true")
    parser.add_argument(
        "--nose-pocket", action="store_true",
        help="Fit the receiving hatch pockets with the removable curved-end cradle.",
    )
    parser.add_argument(
        "--pillar-clearance", action="store_true",
        help="Open the right hand in place and clear the B-pillar flange before withdrawing.",
    )
    parser.add_argument(
        "--fixtures", choices=("order", "pilot", "shipment"), default="order"
    )
    parser.add_argument(
        "--physics-profile",
        choices=("standard", "idle-stock-250hz", "sleep-250hz", "sleep-200hz"),
        default="standard",
    )
    parser.add_argument(
        "--device-torques",
        action="store_true",
        help="Compute the 500 Hz joint torques on CUDA between MuJoCo Warp step1 and step2.",
    )
    parser.add_argument("--models", type=Path, default=sonic.HERE / ".sonic-models")
    parser.add_argument(
        "--reference-pose",
        action="store_true",
        help="Use direct simulated pelvis pose for navigation ablation.",
    )
    parser.add_argument(
        "--orders", help="Ordered zero-based source:target cells, e.g. 1:1,4:4,7:7."
    )
    parser.add_argument(
        "--yield-to-station",
        action="store_true",
        help="Let browser work orders use the GPU first.",
    )
    args = parser.parse_args()
    orders = None
    if args.orders:
        try:
            orders = [
                tuple(map(int, pair.split(":"))) for pair in args.orders.split(",")
            ]
            valid = all(
                len(pair) == 2
                and all(
                    0
                    <= cell
                    < (15 if args.layout == "compact" else 3 * args.units_per_family)
                    for cell in pair
                )
                for pair in orders
            )
        except ValueError:
            valid = False
        if not valid:
            parser.error("Each source:target pair must name loaded cells (zero-based).")
    summary = run(
        args.out,
        len(orders) if orders else args.count,
        args.seed,
        args.gait,
        args.device,
        not args.reference_pose,
        args.models,
        orders,
        args.device_torques,
        args.units_per_family,
        args.arm_body_contact,
        args.grip_fixture,
        args.layout,
        args.physics_profile,
        args.free_wrist_turn,
        args.yield_to_station,
        args.seat_feedback,
        args.grasp_feedback,
        args.fixtures,
        args.guarded_release,
        args.pillar_clearance,
        args.nose_pocket,
        measured_dwell=args.measured_dwell,
        solver_capacity=args.solver_capacity,
    )
    if summary.get("stop_reason") == "solver_capacity_exceeded":
        raise SystemExit(2)


if __name__ == "__main__":
    main()
