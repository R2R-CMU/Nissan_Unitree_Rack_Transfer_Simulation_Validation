"""Read actual workpiece orientations, release and target support from the recorded physics."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from .blender_model import recorded_model


def rotation_angle(matrix):
    return float(
        np.rad2deg(np.arccos(np.clip((np.trace(matrix) - 1.0) * 0.5, -1.0, 1.0)))
    )


def inspect_run(folder, summary_name="summary.json"):
    root = Path(folder)
    result = json.loads((root / summary_name).read_text())
    if result.get("layout") != "compact perpendicular racks":
        raise ValueError("Expected a compact, right-angle rack scene.")
    model = recorded_model(root / "scene.xml")
    d = mujoco.MjData(model)
    a = np.load(root / "trajectory.npz", allow_pickle=False)
    times, order, angles, phase = a["time"], a["order_index"], a["qpos"], a["phase"]
    cart = model.body("target_cart").id
    rows = []
    for number, scored in enumerate(result["transfers"]):
        who = result["orders"][number]
        unit = who["unit"]
        part = model.body(unit).id
        geoms = set(np.flatnonzero(model.geom_bodyid == part).tolist())
        prefix = f"target_cell{who['target'] + 1:02d}"
        shelf = model.geom(prefix + "_shelf").id
        supports = {shelf} | {
            g
            for g in range(model.ngeom)
            if model.geom(g).name.startswith((prefix + "_saddle", prefix + "_dunnage"))
        }
        faces = {
            mujoco_id
            for mujoco_id in range(model.ngeom)
            if model.body(model.geom_bodyid[mujoco_id]).name.startswith(
                ("right_hand_", "left_hand_")
            )
            or model.body(model.geom_bodyid[mujoco_id]).name.endswith("wrist_yaw_link")
        }
        frames = np.flatnonzero(order == number)
        stop = int(frames[-1]) + (int(frames[-1]) + 1 < len(times))
        roll = np.deg2rad(result["commanded_part_roll_deg"])
        target = np.array(
            [
                [1.0, 0.0, 0.0],
                [0.0, np.cos(roll), -np.sin(roll)],
                [0.0, np.sin(roll), np.cos(roll)],
            ]
        )

        yaw = np.deg2rad(
            result.get("hatch_pre_roll_yaw_deg", 0)
            if who["family"] == "upper_hatch_finisher"
            else 0
        )
        pre_yaw = np.array(
            [
                [np.cos(yaw), -np.sin(yaw), 0.0],
                [np.sin(yaw), np.cos(yaw), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        target = target @ pre_yaw

        def evaluate(
            i,
            part=part,
            geoms=geoms,
            shelf=shelf,
            supports=supports,
            faces=faces,
            target=target,
            pre_yaw=pre_yaw,
        ):
            d.qpos[:] = angles[i]
            mujoco.mj_forward(model, d)
            R = d.xmat[cart].reshape(3, 3).T @ d.xmat[part].reshape(3, 3)
            canonical = R @ pre_yaw.T
            contacts = set()
            support = False
            for c in d.contact[: d.ncon]:
                x, y = map(int, c.geom)
                if x in geoms:
                    contacts.add(y)
                    support |= y in supports and c.frame[2] < -0.17
                if y in geoms:
                    contacts.add(x)
                    support |= x in supports and c.frame[2] > 0.17
            return {
                "time_s": float(times[i]),
                "phase": str(phase[i]),
                "measured_roll_deg": float(
                    np.degrees(np.arctan2(canonical[2, 1], canonical[2, 2]))
                ),
                "angular_error_deg": rotation_angle(target.T @ R),
                "edge_tilt_deg": float(np.rad2deg(np.arcsin(min(1.0, abs(R[2, 2]))))),
                "target_shelf_contact": shelf in contacts,
                "target_pocket_support": bool(support),
                "any_hand_surface_contact": bool(faces & contacts),
            }

        freed = None
        for i in frames[np.isin(phase[frames], ("open", "withdraw"))]:
            candidate = evaluate(int(i))
            if not candidate["any_hand_surface_contact"]:
                freed = candidate
                break
        end = evaluate(stop)
        retained = evaluate(len(times) - 1)
        settled = bool(
            end["target_pocket_support"]
            and not end["any_hand_surface_contact"]
            and end["angular_error_deg"] <= 20.0
            and end["edge_tilt_deg"] <= 15.0
        )
        listed = [
            q
            for q in result.get("final_pocket_checks", [])
            if q["unit"] == unit and q["cell"] == who["target"]
        ]
        still_in_slot = bool(
            result.get("inventory", {}).get("target", [None] * 15)[who["target"]]
            == unit
        )
        retained_ok = bool(
            settled
            and scored["success"]
            and still_in_slot
            and retained["target_pocket_support"]
            and not retained["any_hand_surface_contact"]
            and retained["angular_error_deg"] <= 20.0
            and retained["edge_tilt_deg"] <= 15.0
            and all(q["sole_occupant"] for q in listed)
        )
        rows.append(
            {
                "order": number + 1,
                "unit": unit,
                "family": who["family"],
                "zero_based_slot": who["target"],
                "controller_success": scored["success"],
                "position_error_mm": round(float(scored["error_m"]) * 1000, 2),
                "first_clear_of_all_digits_and_both_palms": freed,
                "end_of_this_order": end,
                "end_of_recording": retained,
                "retained_accepted_at_last_frame": retained_ok,
                "settled_orientation_and_physical_release": settled,
                "accepted_position_release_and_orientation": bool(
                    scored["success"] and settled
                ),
            }
        )
    checked = {
        "source": summary_name,
        "goal_roll_deg": result["commanded_part_roll_deg"],
        "note": "Angles are computed from the free part relative to the assembly cart. Release requires separation from every modeled digit and wrist-yaw palm surface on both hands. Final checks use the design gates of 20 degrees orientation error and 15 degrees tilt from upright.",
        "accepted": sum(
            row["accepted_position_release_and_orientation"] for row in rows
        ),
        "retained_accepted_at_last_frame": sum(
            row["retained_accepted_at_last_frame"] for row in rows
        ),
        "orders_requested": result["orders_requested"],
        "orders": rows,
    }
    (root / "verified-poses.json").write_text(json.dumps(checked, indent=2) + "\n")
    return checked


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--summary", default="summary.json")
    args = cli.parse_args()
    print(inspect_run(args.folder, args.summary)["accepted"])
