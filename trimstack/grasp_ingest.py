"""Offline CAD ingress. The frozen workcell is read-only; all extra files go to a new package."""

import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, QhullError

from .grasp_bench import digest, nums


def validate_mesh(path, spec):
    import trimesh

    if spec.get("units") != "m":
        raise ValueError(
            "Declare units=m and provide a metric mesh. No automatic rescaling."
        )
    mesh = trimesh.load_mesh(path, process=True)
    if not isinstance(mesh, trimesh.Trimesh) or not np.isfinite(mesh.vertices).all():
        raise ValueError("Expected one finite triangulated solid")
    if not mesh.is_volume or mesh.body_count != 1:
        raise ValueError("Expected one watertight, consistently wound outward solid")
    if np.any(mesh.extents < 0.0001) or np.any(mesh.extents > 2):
        raise ValueError("Part outside the metric trim fixture envelope. Check units.")
    if np.max(abs(mesh.bounds.mean(axis=0))) > 1e-4:
        raise ValueError(
            "Expected the part origin at its bounding-box center (+/- 0.1 mm)"
        )
    if "mass_kg" not in spec or "mass_bounds_kg" not in spec:
        raise ValueError("Mass and bounds required")
    mass = spec["mass_kg"]
    low, high = spec["mass_bounds_kg"]
    if not (0 < low <= mass <= high <= spec["payload_limit_kg"]):
        raise ValueError("Invalid mass interval or payload exceeded")
    if not spec.get("material") or not (0 < spec.get("friction", 0) <= 1):
        raise ValueError("Declare material and a positive friction estimate up to 1")
    mesh.density = mass / mesh.volume
    if not np.isfinite(mesh.center_mass).all():
        raise ValueError("Non-finite center of mass")
    check_inertia(mesh.moment_inertia)
    return mesh


def check_inertia(inertia):
    inertia = np.asarray(inertia, dtype=float)
    if (
        inertia.shape != (3, 3)
        or not np.isfinite(inertia).all()
        or not np.allclose(inertia.T, inertia)
    ):
        raise ValueError("Invalid inertia tensor")
    eig = np.linalg.eigvalsh(inertia)
    if not (eig[0] > 0 and eig.sum() > 2 * eig[-1]):
        raise ValueError("Nonphysical principal inertias")


def contact_meshes(mesh, folder, n):
    """Conservative surface patches. Each includes whole triangles, never a shell-wide hull."""
    import trimesh

    centers = mesh.triangles_center
    todo = [(np.arange(len(centers)), n)]
    files = []
    while todo:
        ids, count = todo.pop()
        if count > 1 and len(ids) > 12:
            xyz = centers[ids]
            weight = np.ptp(xyz, axis=0)
            a = count // 2
            split = round(len(ids) * a / count)
            order = np.argsort(xyz[:, weight.argmax()], kind="stable")
            todo.extend([(ids[order[split:]], count - a), (ids[order[:split]], a)])
            continue
        points = np.unique(mesh.triangles[ids].reshape(-1, 3), axis=0)
        try:
            hull = ConvexHull(points)
        except QhullError:
            # Preserve the outside plane. Add a point on the interior side of a flat patch.
            j = ids[0]
            points = np.vstack([points, centers[j] - 0.0001 * mesh.face_normals[j]])
            hull = ConvexHull(points)
        if hull.volume < 1e-14:
            raise ValueError(
                "Degenerate contact patch. Repair CAD or reduce patch count."
            )
        f = folder / f"collision_{len(files):03d}.obj"
        local = trimesh.Trimesh(vertices=points, faces=hull.simplices)
        local.remove_unreferenced_vertices()
        local.fix_normals()
        f.write_text(trimesh.exchange.obj.export_obj(local, digits=12))
        files.append(f.name)
    return files


def package(mesh_path, output, pid, spec):
    """Build two contact resolutions and one measured/estimated inertia in the same body frame."""
    if not re.fullmatch("[A-Za-z0-9_-]+", pid):
        raise ValueError("Invalid part ID")
    out = Path(output)
    mesh = validate_mesh(mesh_path, spec)
    if any((out / name / pid).exists() for name in ["parts", "fine"]):
        raise FileExistsError(
            "Choose a fresh output path. Existing part data is immutable."
        )
    for profile, target in [("parts", 128), ("fine", 288)]:
        d = out / profile / pid
        d.mkdir(parents=True, exist_ok=False)
        mesh.export(d / "visual.stl")
        files = contact_meshes(mesh, d, target)
        m = {
            "id": pid,
            "units": "m",
            "mass_kg": spec["mass_kg"],
            "size_m": mesh.extents.tolist(),
            "com_m": mesh.center_mass.tolist(),
            "inertia_kg_m2": mesh.moment_inertia.tolist(),
            "collision_files": files,
            "visual": "visual.stl",
            "input_sha256": digest(mesh_path),
            "inertia_model": "uniform effective density over the closed solid",
            "contact_note": "Recursive convex surface patches. Check exact skin at contacts. No inferred clips.",
        }
        (d / "properties.json").write_text(json.dumps(m, indent=2, allow_nan=False))
        xml = ET.Element("mujoco", model=pid)
        ET.SubElement(xml, "compiler", inertiafromgeom="false")
        assets = ET.SubElement(xml, "asset")
        world = ET.SubElement(xml, "worldbody")
        ET.SubElement(world, "geom", type="plane", size="1 1 .02")
        body = ET.SubElement(
            world,
            "body",
            name=pid,
            pos=nums([0.0, 0.0, 0.1 + float(mesh.extents[2]) / 2]),
        )
        ET.SubElement(body, "freejoint")
        J = mesh.moment_inertia
        ET.SubElement(
            body,
            "inertial",
            pos=nums(mesh.center_mass),
            mass=str(spec["mass_kg"]),
            fullinertia=nums([*np.diag(J), J[0, 1], J[0, 2], J[1, 2]]),
        )
        for i, f in enumerate(files):
            ET.SubElement(assets, "mesh", name=f"h{i}", file=f, inertia="shell")
            ET.SubElement(
                body,
                "geom",
                density="0",
                type="mesh",
                mesh=f"h{i}",
                friction=nums([spec["friction"], 0.002, 0.0001]),
            )
        ET.ElementTree(xml).write(d / "drop.xml")
    return out
