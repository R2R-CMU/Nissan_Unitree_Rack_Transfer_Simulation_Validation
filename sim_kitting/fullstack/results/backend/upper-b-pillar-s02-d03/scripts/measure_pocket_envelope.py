"""Offline rigid collision envelope clipped at the divider's front plane."""

import sys, json, itertools
from pathlib import Path
import numpy as np, mujoco
import cv2

from sim_kitting.fullstack.compact_cell import YAW, local
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.physics import rz

folder = Path(sys.argv[1])
m = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
d = mujoco.MjData(m)
a = np.load(folder / "trajectory.npz")
bid = m.body("part_02").id
shapes = []
for g, b in enumerate(m.geom_bodyid):
    name = m.body(b).name
    if not m.geom_contype[g] or not (
        name == "part_02"
        or name.startswith("right_hand_")
        or name == "right_wrist_yaw_link"
    ):
        continue
    typ = m.geom_type[g]
    r = m.geom_size[g]
    if typ == mujoco.mjtGeom.mjGEOM_SPHERE:
        shapes.append((name, g, None, None))
        continue
    if typ == mujoco.mjtGeom.mjGEOM_BOX:
        pts = np.array(list(itertools.product((-1, 1), repeat=3))) * r
    else:
        mesh = m.geom_dataid[g]
        st = m.mesh_vertadr[mesh]
        pts = m.mesh_vert[st : st + m.mesh_vertnum[mesh]]
    edges = None
    shapes.append((name, g, pts, edges))


def bounds(parts):
    if not parts:
        return None
    lo = min(x[0] for x in parts)
    hi = max(x[1] for x in parts)
    return dict(
        width_mm=round(1000 * (hi - lo), 2),
        left_margin_mm=round(1000 * (lo + 0.1095), 2),
        right_margin_mm=round(1000 * (0.1095 - hi), 2),
    )


def frame(t):
    i = np.argmin(abs(a["time"] - t))
    d.qpos[:] = a["qpos"][i]
    mujoco.mj_kinematics(m, d)
    sections = {"part": [], "hand": []}
    whole = {"part": [], "hand": []}
    plane = 0.373
    for name, g, pts, edges in shapes:
        group = "part" if name == "part_02" else "hand"
        center = local("target", d.geom_xpos[g])
        if pts is None:
            x, y, z = center
            r = m.geom_size[g, 0]
            whole[group].append([y - r, y + r])
            if x + r >= plane:
                dy = np.sqrt(max(0, r * r - max(plane - x, 0.0) ** 2))
                sections[group].append([y - dy, y + dy])
        else:
            point = local(
                "target", pts @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
            )
            projected = cv2.convexHull(np.asarray(point[:, :2], np.float32)).reshape(
                -1, 2
            )
            x = projected[:, 0]
            y = projected[:, 1]
            perimeter = np.arange(len(x))
            edges = np.column_stack([perimeter, np.roll(perimeter, -1)])
            whole[group].append([min(y), max(y)])
            ys = list(y[x >= plane])
            cut = edges[(x[edges[:, 0]] >= plane) != (x[edges[:, 1]] >= plane)]
            if len(cut):
                p, q = cut.T
                ys.extend(y[p] + (y[q] - y[p]) * (plane - x[p]) / (x[q] - x[p]))
            if ys:
                sections[group].append([min(ys), max(ys)])
    R = (
        rz(-YAW["target"])
        @ d.xmat[bid].reshape(3, 3)
        @ placement_rotation("lh_upper_b_pillar").T
    )
    return {
        "time": round(float(a["time"][i]), 3),
        "phase": str(a["phase"][i]),
        "orientation_error_deg": round(
            np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))), 2
        ),
        "rack_axes_error_xyz_deg": np.round(
            np.degrees(
                [
                    np.arctan2(R[2, 1], R[2, 2]),
                    np.arcsin(np.clip(-R[2, 0], -1, 1)),
                    np.arctan2(R[1, 0], R[0, 0]),
                ]
            ),
            2,
        ).tolist(),
        "part_center_local_mm": np.round(
            local("target", d.xpos[bid]) * 1000, 1
        ).tolist(),
        "section": {
            k: bounds(v)
            for k, v in {**sections, "union": sum(sections.values(), [])}.items()
        },
        "unclipped": {
            k: bounds(v) for k, v in {**whole, "union": sum(whole.values(), [])}.items()
        },
    }


r = {
    "divider_start_x_mm": 373,
    "inner_width_mm": 219,
    "samples": [
        frame(t)
        for t in (
            30.5,
            31,
            31.5,
            32.0,
            32.25,
            32.32,
            33.2,
            33.58,
            34.36,
            35.06,
            36.78,
            37.82,
            38.3,
        )
    ],
}
Path("/tmp/r2r-upper-envelope-" + folder.name + ".json").write_text(
    json.dumps(r, indent=2, default=float)
)
for s in r["samples"]:
    print(
        s["time"],
        s["rack_axes_error_xyz_deg"],
        s["part_center_local_mm"],
        s["section"]["union"],
        s["section"]["part"],
        s["section"]["hand"],
    )
