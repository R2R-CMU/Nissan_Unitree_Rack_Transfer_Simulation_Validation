"""Paired gravity-settling test on exact original pocket and part solids. No robot, policy or grasp."""

import argparse
import copy
import json
import xml.etree.ElementTree as ET
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.physics import rz

NUMBERS = 41
OPTIONS = ("original", "short", "absent")


def nums(seq):
    return " ".join("%.16g" % i for i in seq)


def save(p, obj):
    tmp = p.with_suffix(".pending")
    tmp.write_text(
        json.dumps(
            obj,
            indent=2,
            default=lambda v: v.item() if isinstance(v, np.generic) else str(v),
        )
        + "\n"
    )
    tmp.replace(p)


def pocket_scene(path, order, variant, saddle_from=None):
    raw = ET.parse(path)
    full = mj.MjModel.from_xml_path(str(path))
    unit = "part_%02d" % order["source"]
    original = full.body(unit).id
    goal, R = target_point(full, original, order["destination"] - 1, order["family"])
    prefix = "target_cell%02d_" % order["destination"]
    xml = ET.Element("mujoco", model="original stock pocket gravity test")
    ET.SubElement(xml, "compiler", angle="radian", inertiafromgeom="false")
    xml.append(copy.deepcopy(raw.find("option")))
    world = ET.SubElement(xml, "worldbody")
    floor = copy.deepcopy(raw.find(".//worldbody/geom[@name='floor']"))
    floor.attrib.pop("material", None)
    world.append(floor)
    cart = copy.deepcopy(raw.find(".//body[@name='target_cart']"))
    part = copy.deepcopy(raw.find(".//body[@name='%s']" % unit))
    for b in (cart, part):
        for child in list(b):
            if child.tag == "freejoint":
                continue
            if (
                child.tag == "geom"
                and child.get("name")
                and full.geom_contype[full.geom(child.get("name")).id]
            ):
                child.attrib.pop("material", None)
                continue
            b.remove(child)
    ET.SubElement(
        part,
        "inertial",
        mass=str(full.body_mass[original]),
        pos=nums(full.body_ipos[original]),
        quat=nums(full.body_iquat[original]),
        diaginertia=nums(full.body_inertia[original]),
    )
    changed = []
    for k in (0, 1):
        g = cart.find("geom[@name='%sdunnage%d']" % (prefix, k))
        assert g is not None
        if variant == "absent":
            cart.remove(g)
            changed.append(g.get("name"))
        elif variant == "short":
            p = np.fromstring(g.get("pos"), sep=" ")
            sz = np.fromstring(g.get("size"), sep=" ")
            assert sz[0] > 0.031
            # Remove 60.7 mm from front, retaining the original back, lateral gap, top and material.
            p[0] += 0.0607 / 2
            sz[0] -= 0.0607 / 2
            g.set("pos", nums(p))
            g.set("size", nums(sz))
            changed.append(g.get("name"))
    new_supports = {}
    if saddle_from is not None:
        template = f"target_cell{saddle_from:02d}_"
        offset = (
            full.geom_pos[full.geom(prefix + "shelf").id]
            - full.geom_pos[full.geom(template + "shelf").id]
        )
        for k in (0, 1):
            name = prefix + "saddle" + str(k)
            if cart.find(f"geom[@name='{name}']") is not None:
                assert template == prefix
                continue
            existing = template + "saddle" + str(k)
            support = copy.deepcopy(cart.find(f"geom[@name='{existing}']"))
            support.set("name", name)
            support.set("pos", nums(full.geom_pos[full.geom(existing).id] + offset))
            cart.append(support)
            new_supports[name] = (existing, offset)
    world.extend([cart, part])
    model = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    data = mj.MjData(model)
    assert (
        model.nq == 7
        and model.nv == 6
        and model.neq == model.nu == 0
        and model.nmocap == 0
        and model.njnt == 1
    )
    bid = model.body(unit).id
    assert np.isclose(model.body_mass[bid], full.body_mass[original])
    assert np.allclose(model.body_inertia[bid], full.body_inertia[original])
    # All contact-related and shape parameters must match the archived plant, except the two named cuts.
    attrs = (
        "geom_contype",
        "geom_conaffinity",
        "geom_type",
        "geom_pos",
        "geom_size",
        "geom_quat",
        "geom_friction",
        "geom_condim",
        "geom_solref",
        "geom_solimp",
        "geom_margin",
        "geom_gap",
    )
    for g in range(model.ngeom):
        name = model.geom(g).name
        ref, delta = new_supports.get(name, (name, np.zeros(3)))
        orig = full.geom(ref).id
        for key in attrs:
            if (
                name in changed
                and variant == "short"
                and key in ("geom_pos", "geom_size")
            ):
                continue
            expected = getattr(full, key)[orig]
            if name in new_supports and key == "geom_pos":
                expected = expected + delta
            assert np.allclose(getattr(model, key)[g], expected), (name, key)
    assert sum(model.geom_bodyid == model.body("target_cart").id) == sum(
        (full.geom_bodyid == full.body("target_cart").id) & (full.geom_contype != 0)
    ) - (2 if variant == "absent" else 0) + len(new_supports)
    return model, data, bid, goal, R, prefix


def contacts(md):
    m, d, b, g, R, prefix = md
    pair = d.contact.geom[: d.ncon]
    side = m.geom_bodyid[pair] == b
    mask = side.any(1) & (d.contact.dist[: d.ncon] <= 0.0005)
    neigh = np.where(side[mask, 0], pair[mask, 1], pair[mask, 0])
    up = np.where(
        side[mask, 0],
        -d.contact.frame[: d.ncon, 2][mask],
        d.contact.frame[: d.ncon, 2][mask],
    )
    names = [m.geom(x).name for x in neigh]
    surfaces = sorted(
        {
            name.replace(prefix, "")
            for name, n in zip(names, up)
            if name.startswith(
                (prefix + "saddle", prefix + "dunnage", prefix + "shelf")
            )
            and n > 0.17
        }
    )
    overlaps = [
        (max(0.0, -1000 * float(c)), name)
        for c, name in zip(d.contact.dist[: d.ncon][mask], names)
        if c < 0.0
    ]
    overlaps.sort(reverse=True)
    return surfaces, ("floor" in names), overlaps


def place(md, goal, rot):
    m, d, *_ = md
    mj.mj_resetData(m, d)
    d.qpos[:3] = goal
    mj.mju_mat2Quat(d.qpos[3:], rot.ravel())
    mj.mj_forward(m, d)
    assert not np.any(d.qvel)


def metric(md):
    m, d, b, g, R, prefix = md
    A = d.xmat[b].reshape(3, 3)
    errmm = np.linalg.norm(d.xpos[b] - g) * 1000
    deg = np.rad2deg(np.arccos(np.clip((np.trace(R.T @ A) - 1) / 2, -1, 1)))
    roll = abs(np.rad2deg(np.arcsin(np.clip((rz(-YAW["target"]) @ A)[2, 2], -1, 1))))
    surfaces, floor, _ = contacts(md)
    speed = float(np.linalg.norm(d.qvel[:3]))
    angular = float(np.linalg.norm(d.qvel[3:]))
    rest = speed < 0.025 and angular < 0.15
    aligned = errmm < 50 and deg <= 20 and roll <= 15
    return dict(
        support=surfaces,
        position_mm=round(float(errmm), 2),
        angle_deg=round(float(deg), 2),
        tilt_deg=round(float(roll), 2),
        speed_m_s=round(speed, 5),
        angular_rad_s=round(angular, 5),
        rest=bool(rest),
        pose_tolerance=bool(aligned),
        floor=floor,
    )


def settle(md):
    m, d, *_ = md
    seen_floor = False
    late = []
    for _ in range(130):  # 2.6 simulated seconds, 20 ms sampled for any floor impact
        mj.mj_step(m, d, nstep=5)
        mj.mj_forward(m, d)
        seen_floor |= contacts(md)[1]
        if len(late) or d.time >= 2.3 - 1e-6:
            late.append(metric(md))
    r = late[-1]
    r.update(
        floor_any=bool(seen_floor),
        stable_supported=all(x["rest"] and x["support"] for x in late),
        pass_pose_and_support=all(
            x["rest"] and x["support"] and x["pose_tolerance"] for x in late
        )
        and not seen_floor,
    )
    return r


def perturb():
    rng = np.random.default_rng(294619)
    out = [(0.0, 0.0, 0.0, 0.0, 0.0, 0.015)]
    for _ in range(NUMBERS - 1):
        out.append(
            (
                *rng.uniform(-0.014, 0.014, 2),
                *np.radians(rng.uniform([-5, -5, -8], [5, 5, 8])),
                rng.uniform(0.010, 0.035),
            )
        )
    return out


def tilt(x, y, z):
    rx = np.array([[1, 0, 0], [0, np.cos(x), -np.sin(x)], [0, np.sin(x), np.cos(x)]])
    ry = np.array([[np.cos(y), 0, np.sin(y)], [0, 1, 0], [-np.sin(y), 0, np.cos(y)]])
    return rz(z) @ ry @ rx


def entire(folder, n):
    order = json.loads((folder / "onboard-score.json").read_text())["by_order"][0]
    assert n == order["destination"]
    md = {v: pocket_scene(folder / "scene.xml", order, v) for v in OPTIONS}
    m, d, body, g, R, prefix = md["original"]
    rel = rz(YAW["target"])
    nominal = {}
    rows = []
    attempts = perturb()
    for v, model in md.items():
        place(model, g, R)
        ss, floor, over = contacts(model)
        nominal[v] = dict(
            support=ss,
            max_overlap_mm=round(over[0][0], 5) if over else 0.0,
            overlap_shapes=sorted({name for mm, name in over if mm > 0.01}),
            zero_overlap_at_0_01mm=not any(mm > 0.01 for mm, name in over),
        )
    for i, (x, y, ax, ay, az, h) in enumerate(attempts):
        vR = rel @ tilt(ax, ay, az) @ rel.T @ R
        wanted = g + rel @ np.array([x, y, h])
        adjust = 0.0
        admissible = {}
        for v, s in md.items():
            place(s, wanted, vR)
            ov = contacts(s)[2]
            admissible[v] = not any(mm > 0.01 for mm, name in ov)
        # Common height for ALL three options, so an initial overlap cannot kick a part out.
        while True:
            physical = wanted + [0, 0, adjust]
            free = True
            for v, s in md.items():
                place(s, physical, vR)
                if any(mm > 0.01 for mm, name in contacts(s)[2]):
                    free = False
            if free or adjust >= 0.105:
                break
            adjust += 0.002
        row = dict(
            i=i,
            dx_mm=round(1000 * x, 2),
            dy_mm=round(1000 * y, 2),
            rotation_deg=np.degrees([ax, ay, az]).round(2).tolist(),
            requested_release_mm=round(1000 * h, 1),
            requested_free=admissible,
            release_height_mm=round(1000 * (h + adjust), 1),
            common_free=free,
        )
        if free:
            row["outcomes"] = {v: settle(s) for v, s in md.items()}
        rows.append(row)
    return dict(
        destination=n,
        source=order["source"],
        family=order["family"],
        run=folder.name,
        scene_sha256=sha256((folder / "scene.xml").read_bytes()).hexdigest(),
        nominal=nominal,
        total=len(rows),
        common_valid=sum(r["common_free"] for r in rows),
        cases=rows,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("dest", type=Path)
    parser.add_argument("cells", nargs="+", type=int)
    a = parser.parse_args()
    jobs = {}
    for path in a.root.glob("stock-pilot-am-*-head-rgbd-s[0-9][0-9]"):
        s = json.loads((path / "onboard-score.json").read_text())
        jobs[s["by_order"][0]["destination"]] = path
    a.dest.mkdir(parents=True, exist_ok=True)
    for n in a.cells:
        file = a.dest / f"D{n:02d}.json"
        j = entire(jobs[n], n)
        save(file, j)
        print(
            n,
            j["family"],
            j["common_valid"],
            [
                (
                    v,
                    sum(
                        1
                        for r in j["cases"]
                        if r["common_free"]
                        and r["outcomes"][v]["pass_pose_and_support"]
                    ),
                    sum(
                        1
                        for r in j["cases"]
                        if r["common_free"] and r["outcomes"][v]["floor_any"]
                    ),
                    j["nominal"][v]["max_overlap_mm"],
                )
                for v in OPTIONS
            ],
            flush=True,
        )
