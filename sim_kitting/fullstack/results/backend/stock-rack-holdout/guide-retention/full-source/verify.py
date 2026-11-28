"""Check original-vs-supported release trajectories and physical rack modifications."""

import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from sim_kitting.fullstack.onboard_score import target_point


def load(path):
    return json.loads(path.read_text())


def geom(cart, name):
    item = cart.find(f"geom[@name='{name}']")
    assert item is not None
    return item


def iso_scene(original, variant, index, template):
    base = ET.parse(original / "scene.xml").getroot()
    new = ET.parse(variant / "scene.xml").getroot()
    a = base.find(".//body[@name='target_cart']")
    b = new.find(".//body[@name='target_cart']")
    wanted = f"target_cell{index:02d}_"
    ref = f"target_cell{template:02d}_"
    shift = np.fromstring(
        geom(a, wanted + "shelf").get("pos"), sep=" "
    ) - np.fromstring(geom(a, ref + "shelf").get("pos"), sep=" ")
    changes = {}
    for k in (0, 1):
        guide = wanted + "dunnage" + str(k)
        old = geom(a, guide)
        assert b.find(f"geom[@name='{guide}']") is None
        changes[guide] = {"removed": dict(old.attrib)}
        a.remove(old)
        pad = wanted + "saddle" + str(k)
        newpad = geom(b, pad)
        tpl = geom(a, ref + "saddle" + str(k))
        assert a.find(f"geom[@name='{pad}']") is None
        props = lambda item: {
            k: v for k, v in item.attrib.items() if k not in ("name", "pos")
        }
        assert props(newpad) == props(tpl)
        assert np.allclose(
            np.fromstring(newpad.get("pos"), sep=" "),
            shift + np.fromstring(tpl.get("pos"), sep=" "),
            atol=1e-9,
        )
        changes[pad] = {"added": dict(newpad.attrib), "template": tpl.get("name")}
        b.remove(newpad)

    def canonical(xml):
        text = ET.tostring(xml, encoding="unicode")
        for name in (
            "onboard-frozen-stock-pilot-am",
            "onboard-frozen-stock-supports-aw",
        ):
            text = text.replace(name, "PROJECT")
        return ET.canonicalize(text, strip_text=True)

    assert canonical(base) == canonical(new), (
        "Unexpected change outside assigned pocket's four geoms"
    )
    return {
        "changed_geoms": changes,
        "identical_remaining_scene_sha256": hashlib.sha256(
            canonical(new).encode()
        ).hexdigest(),
    }


def check_sim(folder):
    score = load(folder / "onboard-score.json")
    order = score["by_order"][0]
    scene = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
    d = mujoco.MjData(scene)
    unit = scene.body(f"part_{order['source']:02d}").id
    target, rot = target_point(scene, unit, order["destination"] - 1, order["family"])
    prefix = f"target_cell{order['destination']:02d}_"
    goal_contacts = {}
    other_receiver_contacts = {}
    last_grip = {}
    first_floor = None
    shortest = (np.inf, None, None)
    pad_robot = {}
    steps = {}
    with np.load(folder / "trajectory.npz") as log:
        for t, q, phase in zip(log["time"], log["qpos"], log["phase"]):
            t = float(t)
            phase = str(phase)
            steps.setdefault(phase, round(t, 3))
            d.qpos[:] = q
            mujoco.mj_kinematics(scene, d)
            mujoco.mj_comPos(scene, d)
            mujoco.mj_collision(scene, d)
            error = np.linalg.norm(d.xpos[unit] - target) * 1000
            if error < shortest[0]:
                shortest = (round(float(error), 2), round(t, 3), phase)
            pairs = d.contact.geom[: d.ncon][d.contact.dist[: d.ncon] < 0]
            other_body = scene.geom_bodyid[pairs]
            touching = np.r_[
                pairs[other_body[:, 0] == unit, 1], pairs[other_body[:, 1] == unit, 0]
            ]
            contact_links = {
                scene.body(scene.geom_bodyid[gid]).name for gid in touching
            }
            opposed = any(
                name.startswith("right_hand_thumb") for name in contact_links
            ) and any(
                name.startswith(("right_hand_middle", "right_hand_index"))
                for name in contact_links
            )
            if opposed:
                last_grip = {
                    "last_opposed_s": round(t, 3),
                    "phase": phase,
                    "links": sorted(
                        name for name in contact_links if name.startswith("right_hand_")
                    ),
                }
            for gid in set(touching):
                name = scene.geom(gid).name or ""
                if name == "floor" and first_floor is None:
                    first_floor = round(t, 3)
                if name.startswith(prefix):
                    obs = goal_contacts.setdefault(
                        name, {"first_s": round(t, 3), "first_phase": phase}
                    )
                    obs["last_s"] = round(t, 3)
                elif name.startswith("target_"):
                    other = other_receiver_contacts.setdefault(
                        name, {"first_s": round(t, 3), "first_phase": phase}
                    )
                    other["last_s"] = round(t, 3)
            for g0, g1 in pairs:
                p0 = scene.geom(g0).name or ""
                p1 = scene.geom(g1).name or ""
                if p0.startswith(prefix + "saddle") or p1.startswith(prefix + "saddle"):
                    neighbor = g1 if p0.startswith(prefix + "saddle") else g0
                    bone = scene.body(scene.geom_bodyid[neighbor]).name
                    if bone and not (
                        bone.startswith("part_")
                        or bone.endswith("_cart")
                        or bone == "world"
                    ):
                        obs = pad_robot.setdefault(
                            bone, {"first_s": round(t, 3), "first_phase": phase}
                        )
                        obs["last_s"] = round(t, 3)
    return dict(
        run=folder.name,
        device=score["hardware"]["physics_device"],
        stop=score["stop"],
        terminal_s=score["sim_seconds"],
        accepted=order["accepted"],
        help=order["operator_intervention"],
        drop=order["drop"],
        lift_mm=round(order["lift_m"] * 1000, 1),
        destination=order["destination"],
        final_error_mm=order["position_error_mm"],
        final_angle_deg=order["angular_error_deg"],
        nearest=dict(error_mm=shortest[0], time_s=shortest[1], phase=shortest[2]),
        part_fixture_contacts=goal_contacts,
        part_contacts_elsewhere_on_target_cart=other_receiver_contacts,
        last_opposed_finger_contact=last_grip,
        first_floor_contact_s=first_floor,
        pad_robot_contacts=pad_robot,
        phases=steps,
        head_exposures=score["provenance"]["vision"]["camera_captures"]["head"],
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("results", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    folder = Path(__file__).resolve().parent
    config = load(folder / "protocol.json")
    output = {"cohort": config["cohort"], "planned": len(config["orders"]), "pairs": []}
    for order in config["orders"]:
        suffix = f"-{order['seed']}-head-rgbd-s{order['source']:02d}"
        origin, bare, new = [
            args.results / (cohort + suffix)
            for cohort in [
                config["reference"],
                config["bare_receiver"],
                config["cohort"],
            ]
        ]
        if not (new / "sensor-replay.json").exists():
            continue
        a, b, c = [load(f / "onboard-score.json") for f in [origin, bare, new]]
        assert a["initial_pose"] == b["initial_pose"] == c["initial_pose"]
        assert a["provenance"]["policy_options"] == c["provenance"]["policy_options"]
        assert c["provenance"]["audit_passed"] and not c["provenance"]["vision"][
            "camera_captures"
        ].get("wrist", 0)
        assert {
            k
            for k, v in a["provenance"]["code_sha256"].items()
            if v != c["provenance"]["code_sha256"][k]
        } == {"compact_job.py"}
        receipt = load(new / "sensor-replay.json")
        assert receipt["passed"] and receipt["max_command_delta"] == 0
        geo = iso_scene(
            origin, new, order["destination"], int(order["support_template"][1:])
        )
        output["pairs"].append(
            dict(
                seed=order["seed"],
                identical_initial_poses=True,
                scene=geo,
                sensor_replay=receipt,
                original=check_sim(origin),
                bare=check_sim(bare),
                supported=check_sim(new),
            )
        )
    args.out.write_text(json.dumps(output, indent=2) + "\n")


if __name__ == "__main__":
    main()
