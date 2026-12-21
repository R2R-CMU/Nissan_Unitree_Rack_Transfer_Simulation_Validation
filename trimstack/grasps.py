"""CAD to wrist contacts. Only rank() runs online; no MuJoCo dependency there."""

import hashlib
import json
from collections import Counter
from pathlib import Path

import numpy as np


def rank(
    library,
    T_world_part,
    limit=5,
    *,
    feasible=None,
    validated_only=False,
    clearance_mm=0.0,
    previous_clusters=(),
    release_status=None,
    release_required=False,
):
    """T_a_b maps b coordinates into a. Feasible callback is evaluated in the estimated world.

    release_required (pre-registered, default off): keep only candidates whose release_status[id] is 'pass'. The status is
    the set-down and release plan at the nominal hold and dock aim (NOTES 39t); it is passed in, not read from the library,
    and no grasp is named here. With release_required True and no release_status the call is refused.
    """
    T = np.asarray(T_world_part, dtype=float)
    if (
        T.shape != (4, 4)
        or not np.isfinite(T).all()
        or not np.allclose(T[3], [0, 0, 0, 1])
        or not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-4)
        or np.linalg.det(T[:3, :3]) <= 0
    ):
        raise ValueError("Invalid estimated part frame")
    if limit < 1 or clearance_mm < 0:
        raise ValueError("Positive shortlist and nonnegative margin required")
    if release_required and release_status is None:
        raise ValueError("release_required needs a release_status map")
    skipped = {tuple(k) for k in previous_clusters}
    result = []
    for c in library["candidates"]:
        if validated_only and not c.get("validated", False):
            continue
        if tuple(c.get("cluster", ())) in skipped:
            continue
        if c.get("sampled_rack_lower_mm", 0.0) < clearance_mm:
            continue
        if release_required and release_status.get(c["id"]) != "pass":
            continue
        A = T @ np.asarray(c["T_part_hand"])
        if (
            A.shape != (4, 4)
            or not np.isfinite(A).all()
            or not np.allclose(A[3], [0, 0, 0, 1])
            or not np.isclose(np.linalg.det(A[:3, :3]), 1.0, atol=1e-4)
        ):
            raise ValueError("Invalid candidate transform")
        p = {**c, "T_world_hand": A.tolist()}
        if feasible is None or feasible(p):
            result.append(p)
    return sorted(
        result,
        key=lambda c: -(int(c["validated"]) * 100 + c.get("sort_score", c["quality"])),
    )[:limit]


def _synergies(rng, n, mode):
    tight = mode == "aligned"
    a = 0.26 if tight else 0.43
    yaw = rng.uniform(-a, a, n)
    pitch = rng.uniform(-a, a, n)
    spread = rng.uniform(-0.5, 0.5, n)
    opened = np.zeros((n, 7))
    opened[:, 0] = spread
    opened[:, 1] = (
        rng.uniform(-0.92, -0.35, n) if tight else rng.uniform(-0.99, -0.37, n)
    )
    opened[:, 2] = rng.uniform(-1.50, -0.85, n) - opened[:, 1] - 0.6
    opened[:, [3, 5]] = rng.uniform(0, 0.20, (n, 2))
    opened[:, [4, 6]] = rng.uniform(0, 0.24, (n, 2))
    closed = opened.copy()
    closed[:, 1] = np.maximum(-1.045, closed[:, 1] - rng.uniform(0.16, 0.42, n))
    closed[:, 2] = np.maximum(-1.742, closed[:, 2] - rng.uniform(0.18, 0.40, n))
    closed[:, [3, 5]] += rng.uniform(0.22, 0.52, (n, 2))
    closed[:, [4, 6]] += rng.uniform(0.05, 0.32, (n, 2))
    if mode == "tucked":
        tuck = rng.integers(0, 2, n)
        for j in (0, 1):
            idx = tuck == j
            fingers = slice(3 + 2 * j, 5 + 2 * j)
            opened[idx, fingers] = rng.uniform(
                [1.15, 1.42], [1.55, 1.70], (idx.sum(), 2)
            )
            closed[idx, fingers] = opened[idx, fingers]
    return opened, closed, pitch, yaw


def _screen(b, pose0, openq, closeq, details=False, approach=(1.0, 0.0, 0.0), offsets=(0.022, 0.044, 0.068)):
    d = b.d

    def query(p, q):
        b.update(p, q)
        return b.hits()

    a, z = query(pose0, openq)
    if ((a == 0) & (z != 5)).any():
        return "fixture"
    if (a > 0).any():
        return "open-contact"
    p = pose0.copy()
    # approach: the wrist starts `offset` behind pose0 along -approach (default +x: the hand comes from -x)
    u = np.asarray(approach, float)
    for offset in offsets:
        p[:3] = pose0[:3] - offset * u
        a, z = query(p, openq)
        if ((a != 0) | (z != 5)).any():
            return "blocked-approach"
    touched = {}
    for t in (0.15, 0.30, 0.45, 0.60, 0.78, 1.0):
        a, z = query(pose0, openq + t * (closeq - openq))
        if ((a == 0) & (z != 5)).any():
            return "closing-on-rack"
        if (a == 1).any():
            return "palm-contact"
        for j in np.unique(a[a >= 2]):
            if j in touched:
                continue
            ids = np.flatnonzero(a == j)
            sel = ids[np.argmin(d.contact.dist[ids])]
            pos = d.contact.pos[sel].copy()
            normal = d.contact.frame[sel, :3].copy()
            if b.groups[d.contact.geom[sel, 0]] == 5:
                normal = -normal
            touched[int(j)] = [float(t), pos, normal]
        if len(touched) == 3:
            break
    if not (2 in touched and len(touched) >= 2):
        return "one-sided"
    fingers = [j for j in touched if j != 2]
    thumb = touched[2]
    opp = np.array([-(thumb[2] @ touched[j][2]) for j in fingers])
    if opp.max() < 0.32:
        return "oblique"
    span = np.array([touched[j][1][0] - thumb[1][0] for j in fingers])
    quality = (
        1.5 * opp.mean()
        + 0.5 * len(fingers)
        + 0.7 * np.clip(span.mean() / 0.05, -1, 1)
        - np.std([t[0] for t in touched.values()])
    )
    return quality, touched


def _sample(b, seed, count, mode="wide"):
    tight = mode == "aligned"
    from .grasp_bench import NAMES, Rot, T

    rng = np.random.default_rng(seed)
    inv = np.linalg.inv(b.T)
    n = count
    tri = b.triangles @ b.T[:3, :3].T + b.T[:3, 3]
    norm = b.normals @ b.T[:3, :3].T
    xyz = tri.mean(axis=1)
    area = np.linalg.norm(
        np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1
    )
    allow = (
        (xyz[:, 0] < (0.045 if tight else 0.063))
        & (xyz[:, 0] > (0.006 if tight else 0.004))
        & (abs(norm[:, 0]) < 0.7)
        & (xyz[:, 2] > -0.075)
    )
    if not allow.any():
        raise ValueError("No accessible frontal surface")
    weights = area * allow * np.exp(-xyz[:, 0] / 0.018)
    j = rng.choice(len(xyz), n, p=weights / weights.sum())
    p = xyz[j]
    normal = norm[j] * rng.choice([-1.0, 1.0], n)[:, None]
    roll = np.arctan2(normal[:, 2], normal[:, 1]) + rng.normal(
        0, 0.27 if tight else 0.44, n
    )
    opened, closed, pitch, yaw = _synergies(rng, n, mode)
    R = Rot.from_euler("xyz", np.stack([roll, pitch, yaw], axis=1))
    mat = R.as_matrix()
    q = opened
    l = -0.0458 * np.sin(q[:, 1]) - 0.036 * np.sin(q[:, 1] + q[:, 2])
    u = 0.0163 + 0.0458 * np.cos(q[:, 1]) + 0.036 * np.cos(q[:, 1] + q[:, 2])
    pad = np.array([0.0645 + l * np.cos(q[:, 0]), u, -l * np.sin(q[:, 0])]).T
    anchored = (
        p
        + mat[:, :, 1]
        * (rng.uniform(0.014, 0.027, n) if tight else rng.uniform(0.0134, 0.021, n))[
            :, None
        ]
    )
    xyz = anchored - R.apply(pad)
    poses = np.c_[xyz, np.roll(R.as_quat(), 1, axis=1)]
    candidates = []
    reasons = Counter()
    limits = b.limits
    in_range = (
        (np.minimum(opened, closed) >= limits[:, 0])
        & (np.maximum(opened, closed) <= limits[:, 1])
    ).all(axis=1)
    for i in range(n):
        if not in_range[i]:
            reasons["joint-limit"] += 1
            continue
        checked = _screen(b, poses[i], opened[i], closed[i])
        if isinstance(checked, str):
            reasons[checked] += 1
            continue
        q, ts = checked
        touched = [
            {
                "digit": ["thumb", "index", "middle"][j - 2],
                "closure_fraction": a,
                "point_part_m": (inv[:3, :3] @ p + inv[:3, 3]).tolist(),
                "normal_part": (inv[:3, :3] @ u).tolist(),
            }
            for j, (a, p, u) in ts.items()
        ]
        H = inv @ T(mat[i], xyz[i])
        candidates.append(
            {
                "id": f"{b.pid}-{seed}-{i}",
                "T_part_hand": H.tolist(),
                "open": dict(zip(NAMES, opened[i].tolist())),
                "close": dict(zip(NAMES, closed[i].tolist())),
                "approach_m": 0.08,
                "quality": float(q),
                "validated": False,
                "contacts": touched,
            }
        )
    return candidates, reasons


def _sample_ensemble(b, program):
    samples = []
    rejected = Counter()
    for seed, n, mode in program:
        c, r = _sample(b, seed, n, mode)
        samples += c
        rejected.update(r)
    return samples, rejected


# Fixed before the held-out suite. Each seed gets its own wrist/finger distribution.
SEARCH = ((37, 12000, "aligned"), (83, 100000, "wide"), (123, 140000, "tucked"))


def soften(candidate, increment):
    """Bound commanded overtravel beyond the initial contact sample for each digit."""
    from .grasp_bench import NAMES

    start = np.ones(7)
    for h in candidate["contacts"]:
        i = 2 * ["thumb", "index", "middle"].index(h["digit"]) + 1
        start[i : i + 2] = h["closure_fraction"]
    q, r = [np.array([candidate[k][j] for j in NAMES]) for k in ("open", "close")]
    end = q + np.sign(r - q) * np.minimum(
        np.abs(r - q), np.maximum(0, start - 0.12) * np.abs(r - q) + increment
    )
    return {
        **candidate,
        "id": candidate["id"] + "-c" + str(round(increment * 1000)),
        "close": dict(zip(NAMES, end.tolist())),
        "closure_allowance_rad": increment,
    }


def _refine(candidates):
    """Softer closures are separate motor commands, not extra CAD samples."""
    for c in candidates:
        # Test several commands for each opposed grip to avoid commanding through the object.
        for allowance in (0.042, 0.080, 0.120):
            yield soften(c, allowance)
        yield c


def _contact_review(b, c, approved=(), keepout=()):
    """Nearest exact triangle by bounding sphere, verified by point-to-triangle distances."""
    from scipy.spatial import cKDTree
    from trimesh.triangles import closest_point

    if not hasattr(b, "tree"):
        centers = b.triangles.mean(axis=1)
        b.tree = cKDTree(centers)
        b.radius = np.max(np.linalg.norm(b.triangles - centers[:, None, :], axis=2))

    def contained(p, boxes):
        return any(
            np.all((np.array(lo) <= p) & (p <= np.array(hi))) for lo, hi in boxes
        )

    gaps = []
    for h in c["contacts"]:
        p = np.array(h["point_part_m"])
        d, _ = b.tree.query(p)
        idx = b.tree.query_ball_point(p, d + b.radius + 1e-9)
        near = closest_point(b.triangles[idx], np.broadcast_to(p, (len(idx), 3)))
        dist = np.linalg.norm(near - p, axis=1)
        q = near[dist.argmin()]
        h["skin_point_m"] = q.tolist()
        h["skin_error_mm"] = round(float(dist.min()) * 1000, 4)
        if contained(q, keepout) or (approved and not contained(q, approved)):
            return "outside-contact-mask"
        gaps.append(float(dist.min()))
    if max(gaps) > 0.003:
        return "skin-gap"
    return ""


def _clearance(b, c):
    from .grasp_bench import NAMES, pose

    h = pose(b.T @ np.asarray(c["T_part_hand"]))
    q, r = [np.array([c[k][j] for j in NAMES]) for k in ("open", "close")]
    vals = []
    for t in np.linspace(-1, 1, 11):
        p = h.copy()
        p[0] += min(0, t) * c["approach_m"]
        b.update(p, q + max(0, t) * (r - q))
        vals.append([b.gap(b.digit_pairs), b.gap(b.rack_pairs)])
    return np.min(vals, axis=0)


def _geometry(b, candidates, spec):
    from .grasp_bench import T

    rejects = []
    pool = []
    for c in candidates:
        why = _contact_review(
            b,
            c,
            spec.get("approved_contact_boxes_m", ()),
            spec.get("keep_out_boxes_m", ()),
        )
        for p in _refine([c]):
            reason = why
            dist, rack = _clearance(b, p)
            if dist < 0:
                reason = "self-crossing"
            if rack < 0:
                reason = "rack-contact"
            F = np.array(p["T_part_hand"])
            weight = spec.get("mass_bounds_kg", [0, b.meta["mass_kg"]])[1] * 9.81
            moment = weight * np.linalg.norm(np.array(b.meta["com_m"]) - F[:3, 3])
            if moment > spec.get("wrist_limit_Nm", 5.0):
                reason = "wrist-moment"
            if reason:
                rejects.append({"id": p["id"], "reason": reason})
                continue
            axis = b.T[:3, :3].T @ np.asarray([1.0, 0.0, 0.0])
            pre = T(p=-p["approach_m"] * axis) @ F
            p.update(
                T_part_pregrasp=pre.tolist(),
                approach_part=axis.tolist(),
                extraction_part=(-axis).tolist(),
                clear_draw_m=b.meta["size_m"][0] + 0.062,
                release=p["open"],
                max_payload_moment_Nm=round(float(moment), 4),
                sampled_digit_lower_mm=round(float(dist) * 1000, 3),
                sampled_rack_lower_mm=round(float(rack) * 1000, 3),
            )
            pool.append(p)
    return pool, rejects


def _prioritize(pool, cap=64):
    """One command per contact cluster first, then alternatives with different squeeze."""
    packet = []
    for c in pool:
        gap = c["sampled_rack_lower_mm"]
        allowance = c.get("closure_allowance_rad", 0.175)
        quality = (
            c["quality"]
            + 0.25 * min(1.0, gap / 2)
            - 2 * abs(allowance - 0.08)
            - 0.12 * max(h["skin_error_mm"] for h in c["contacts"])
        )
        packet.append({**c, "geometry_score": c["quality"], "quality": quality})
    chosen = []
    others = []
    seen = set()
    for c in sorted(packet, key=lambda x: -x["quality"]):
        h = np.array(c["T_part_hand"])
        cluster = tuple(
            np.round(h[:3, 3] / 0.02).tolist() + np.round(h[:3, 1] / 0.3).tolist()
        )
        c["cluster"] = list(map(int, cluster))
        if cluster in seen:
            others.append(c)
            continue
        seen.add(cluster)
        chosen.append(c)
    result = (chosen + others)[:cap]
    for i, c in enumerate(result):
        c["sort_score"] = cap - i
    return result


# Prespecified sensitivity cases. Offsets perturb the commanded wrist frame.
STRESS = {
    "out-left": {"offset": [-0.002, 0.002, 0.0], "roll": 0.01745329252},
    "in-right": {"offset": [0.002, -0.002, 0.0], "roll": -0.01745329252},
    "higher": {"offset": [0.0, 0.0, 0.002]},
    "lower": {"offset": [0.0, 0.0, -0.002]},
    "friction": {"mu_scale": 0.78},
    "mass": {"mass_scale": 1.04, "com_m": [0.003, -0.001, 0.001]},
    "latency": {"delay_ms": 25},
    "softer": {"stiff_time_scale": 1.25},
    "combined": {
        "offset": [0.001, -0.001, 0.001],
        "roll": -0.00873,
        "mu_scale": 0.85,
        "mass_scale": 1.02,
        "com_m": [0.002, 0.001, 0.0],
        "delay_ms": 10,
        "stiff_time_scale": 1.1,
    },
}


def _bench_tests(root, pid, spec, commands, profile, stress=False):
    from .grasp_bench import Bench, run

    checks = []
    if not commands:
        return checks
    b = Bench(root, pid, profile, spec)
    cases = STRESS if stress else {"nominal": {}}
    for name, case in cases.items():
        model = {
            k: v
            for k, v in case.items()
            if k in ("mass_scale", "com_m", "mu_scale", "stiff_time_scale")
        }
        b.vary(**model)
        for c in commands:
            command = {k: v for k, v in case.items() if k not in model}
            res = run(b, c, extract=c["clear_draw_m"], **command)
            res.update(profile=profile, case=name)
            checks.append(res)
    return checks


def _check_design(b, spec):
    from .grasp_bench import Rot
    from .grasp_ingest import check_inertia, validate_mesh

    if "quat_wxyz" in spec and (
        len(spec["quat_wxyz"]) != 4
        or not np.isclose(np.linalg.norm(spec["quat_wxyz"]), 1.0)
    ):
        raise ValueError("Invalid support orientation")
    for k in ("approved_contact_boxes_m", "keep_out_boxes_m"):
        for box in spec.get(k, []):
            v = np.asarray(box)
            if v.shape != (2, 3) or not np.isfinite(v).all() or np.any(v[0] > v[1]):
                raise ValueError("Invalid contact box")
    if b.meta.get("units") != "m":
        raise ValueError("Expected a metric mesh")
    mass = b.meta["mass_kg"]
    hi = spec.get("mass_bounds_kg", [mass, mass])[1]
    if not (0 < mass <= hi <= spec.get("payload_limit_kg", 2.0)):
        raise ValueError("Check measured mass against payload")
    check_inertia(b.meta["inertia_kg_m2"])
    mesh = validate_mesh(
        b.directory / "visual.stl",
        {
            "units": "m",
            "mass_kg": mass,
            "mass_bounds_kg": spec.get("mass_bounds_kg", [mass, mass]),
            "payload_limit_kg": spec.get("payload_limit_kg", 2.0),
            "material": spec.get("material", "polymer, uncalibrated"),
            "friction": spec.get("friction", 0.65),
        },
    )
    if not np.allclose(mesh.extents, b.meta["size_m"], atol=0.0001):
        raise ValueError("CAD bounds and metadata disagree")
    if not np.isfinite(b.m.body_ipos[b.body]).all() or not np.allclose(
        b.m.body_ipos[b.body], b.meta["com_m"], atol=1e-6
    ):
        raise ValueError("COM and body model disagree")
    if not np.isclose(b.m.body_mass[b.body], mass):
        raise ValueError("Mass and body model disagree")
    scene = json.loads((b.root / "scene.json").read_text())
    if b.slot["part"] != b.pid and "source_slot" not in spec:
        raise ValueError("Assign the input to an approved source opening")
    poses = json.loads((b.root / "reports" / "approach.json").read_text())["results"]
    clear = {p["slot"] for p in poses if p["passed"]}
    if b.slot["id"] not in clear:
        raise ValueError("No unloaded opening reach certificate")
    size = np.array(b.slot["size"])
    if b.slot["mode"] == "hang":
        size -= np.array([0.0, 0.004, 0.008])
    u = b.verts @ b.initial[:3, :3].T + b.initial[:3, 3]
    if (
        u[:, 0].max() > size[0]
        or u[:, 0].min() < 0
        or (np.ptp(u, axis=0) > size + 1e-5).any()
    ):
        raise ValueError("Source support or clearance violated")
    target_spec = spec.get(
        "destination_quat_wxyz",
        [next(x["quat"] for x in scene["placements"] if x["slot"] == b.slot["id"])],
    )
    slots = spec.get(
        "destinations",
        [
            s["id"]
            for s in scene["racks"][1]["slots"]
            if b.slot["part"] in s["compatible"]
        ],
    )
    if not slots or not target_spec:
        raise ValueError("No allowed placements")
    dest = {s["id"]: s for s in scene["racks"][1]["slots"]}
    for k in slots:
        if (
            k not in clear
            or k not in dest
            or b.slot["part"] not in dest[k]["compatible"]
        ):
            raise ValueError("Unreachable or incompatible destination class")
        for q in target_spec:
            if len(q) != 4 or not np.isclose(np.linalg.norm(q), 1.0):
                raise ValueError("Invalid destination orientation")
            extent = np.ptp(
                b.verts @ Rot.from_quat(np.roll(q, -1)).as_matrix().T, axis=0
            )
            if (extent > np.asarray(dest[k]["size"]) + 1e-5).any():
                raise ValueError("Destination orientation exceeds opening dimensions")
    if not np.all(np.isfinite(b.limits)) or np.any(b.limits[:, 0] >= b.limits[:, 1]):
        raise ValueError("Invalid finger travel")
    b.settle()
    a, z = b.hits()
    if not ((a == 0) & (z == 5)).any():
        raise ValueError("Missing support at equilibrium")
    if np.linalg.norm(b.d.qvel[-6:-3]) > 0.01:
        raise ValueError("Unstable source support")
    if b.meta["mass_kg"] * 9.81 * (
        np.min((b.verts @ b.T[:3, :3].T)[:, 0]) * -1 - 0.1
    ) > spec.get("wrist_limit_Nm", 5.0):
        raise ValueError(
            "Even a 100 mm insertion would exceed the nominal end-loaded wrist budget"
        )
    return {
        "mode": b.slot["mode"],
        "family": b.slot["part"],
        "destination_quat_wxyz": target_spec,
        "source_quat_wxyz": spec.get(
            "quat_wxyz",
            next(x["quat"] for x in scene["placements"] if x["slot"] == b.slot["id"]),
        ),
        "source_slot_class_m": b.slot["size"],
        "destination_openings": slots,
        "scope": "Single part fit only. Empty-slot reach does not certify loaded reach, contact, release or paired insertion.",
    }


def _signature(root, b, spec, placement, program):
    import mujoco

    from .grasp_bench import digest, hand_hash

    root = Path(root)
    model = {}
    for profile in ("parts", "fine"):
        d = Path(spec.get("package", root)) / profile / b.pid
        meta = json.loads((d / "properties.json").read_text())
        if digest(d / "visual.stl") != digest(b.directory / "visual.stl"):
            raise ValueError("Profile skin mismatch")
        names = [*meta["collision_files"], "drop.xml", "properties.json"]
        model[profile] = hashlib.sha256(
            "".join(digest(d / k) for k in names).encode()
        ).hexdigest()
    signature = {
        "version": 2,
        "part_id": b.pid,
        "mesh_sha256": digest(b.directory / "visual.stl"),
        "hand_sha256": hand_hash(root, spec.get("hand_mjcf")),
        "profiles_sha256": model,
        "source_sha256": {
            n: digest(Path(__file__).with_name(n))
            for n in ("grasps.py", "grasp_bench.py", "grasp_ingest.py")
        },
        "rack_layout_sha256": digest(root / "scene.json"),
        "physics_sha256": digest(spec.get("hand_mjcf", root / "trial.xml")),
        "placement": placement,
        "program": program,
        "mujoco": mujoco.__version__,
        "numpy": np.__version__,
        "settings": {
            k: v for k, v in spec.items() if k not in ("package", "hand_mjcf")
        },
        "stress": STRESS,
    }
    identifier = hashlib.sha256(
        json.dumps(signature, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()
    return {**signature, "artifact_key": identifier}


def _short(root, pid, spec, commands, profile):
    from .grasp_bench import Bench, run

    if not commands:
        return []
    b = Bench(root, pid, profile, spec)
    b.vary()
    return [
        dict(run(b, c, partial=True), profile=profile, case="short")
        for c in commands[:26]
    ]


def _validate(root, pid, spec, commands):
    profiles = ("parts", "fine")
    reports = []
    for name in profiles:
        reports += _bench_tests(root, pid, spec, commands, name)
    both = set.intersection(
        *[
            {r["id"] for r in reports if r["profile"] == name and r["passed"]}
            for name in profiles
        ]
    )
    survivors = [c for c in commands if c["id"] in both] or commands[:2]
    for name in profiles:
        reports += _bench_tests(root, pid, spec, survivors, name, True)
        reports += _short(root, pid, spec, commands, name)
    return reports


def _rerank(commands, results):
    """Conservative two-profile filtering. Short-draw diagnostics never qualify for transport."""
    queue = []
    for c in commands:
        rr = [r for r in results if r["id"] == c["id"]]
        nominal = [r for r in rr if r["case"] == "nominal"]
        short = [r for r in rr if r["case"] == "short"]
        adverse = [r for r in rr if r["case"] in STRESS]
        ok = lambda group, n: len(group) == n and all(r["passed"] for r in group)
        full = ok(nominal, 2)
        limited = ok(short, 2)
        stress = ok(adverse, 2 * len(STRESS))
        if not limited:
            continue
        passed = sum(r["passed"] for r in adverse)
        slip = max(r["peak_slip_mm"] for r in short)
        rot = max(r["peak_angle_rad"] for r in short)
        contact = min(r["opposition"] for r in short)
        force = min(min(r["pad_group_mean_force_N"]) for r in short)
        # Prefer demonstrated stability, torque margin and opposed three-digit support.
        # Full-draw rejection is categorical for transport even if a short probe passes.
        load = max(max(r["peak_load_fraction"]) for r in short)
        score = (
            40 * full
            + 15 * stress
            + 0.25 * passed
            + 2 * c["quality"]
            + 0.65 * min(1, force / 1.5)
            + 4 * contact
            - 0.1 * slip
            - 16 * rot
            - 1.8 * abs(load - 0.6)
        )
        queue.append(
            {
                **c,
                "sort_score": round(float(score), 6),
                "bench_full": full,
                "bench_short": limited,
                "adverse_pass": passed,
                "adverse_count": len(adverse),
                "bench_robust": full and stress,
                "validated": False,
                "scope": "diagnostic short draw only",
            }
        )
    return sorted(queue, key=lambda c: -c["sort_score"])


def _build(
    root, b, spec, placement, program, raw, reasons, *, validate=True, save=None
):
    candidates, rejected = _geometry(b, raw, spec)
    commands = _prioritize(candidates, 100)
    reports = _validate(root, b.pid, spec, commands) if validate else []
    retained = _rerank(commands, reports) if validate else commands
    status = "diagnostic draws only" if validate else "geometry only, no dynamic tests"
    lib = {
        **_signature(root, b, spec, placement, program),
        "experimental": True,
        "frame": "T_A_B maps B coordinates into A. wrist is right_wrist_yaw_link. T_world_hand = T_world_part @ T_part_hand",
        "units": "m, kg, rad, s",
        "scale": 1.0,
        "mass_kg": b.meta["mass_kg"],
        "mass_bounds_kg": spec.get("mass_bounds_kg", [b.meta["mass_kg"]] * 2),
        "com_m": b.meta["com_m"],
        "inertia_kg_m2": b.meta["inertia_kg_m2"],
        "material": spec.get("material", "uncalibrated trim polymer"),
        "friction": spec.get("friction", 0.65),
        "symmetries": spec.get("symmetries", []),
        "approved_contact_boxes_m": spec.get("approved_contact_boxes_m", []),
        "keep_out_boxes_m": spec.get("keep_out_boxes_m", []),
        "uncertainty": b.meta.get("source_scan", {}).get(
            "repair", "Synthetic input. Check contact patches against CAD before use."
        ),
        "count": sum(n for _, n, _ in program),
        "reasons": dict(reasons),
        "screened": len(raw),
        "closure_commands": len(candidates) + len(rejected),
        "geometry_rejections": dict(Counter(v["reason"] for v in rejected)),
        "closure_survivors": len(candidates),
        "bench_budget": len(commands),
        "status": status,
        "holdout": bool(spec.get("synthetic", False)),
        "transport_qualified": 0,
        "candidates": retained,
    }
    if save is not None:
        save = Path(save)
        save.mkdir(exist_ok=True, parents=True)
        proof = {
            "key": lib["artifact_key"],
            "commands": commands,
            "rejected": rejected,
            "tests": reports,
            "excluded_by_budget": [
                x for x in candidates if x["id"] not in {c["id"] for c in commands}
            ],
        }
        for stem, obj in (("_trials", proof), ("", lib)):
            p = save / (b.pid + stem + ".json")
            tmp = p.with_suffix(".tmp")
            tmp.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")
            tmp.replace(p)
    return lib


def generate(
    root, part_id, seed=37, count=None, *, spec=None, save=None, validate=True
):
    """Offline library generation. Count overrides the standard three-seed search."""
    import re

    from .grasp_bench import Bench

    if not re.fullmatch("[A-Za-z0-9_-]+", part_id):
        raise ValueError("Invalid part ID")
    if count is not None and count < 1:
        raise ValueError("Require a positive sample budget")
    spec = spec or {}
    b = Bench(root, part_id, spec=spec)
    design = _check_design(b, spec)
    program = SEARCH if count is None else ((seed, count, "aligned"),)
    raw, reasons = _sample_ensemble(b, program)
    return _build(
        root, b, spec, design, program, raw, reasons, validate=validate, save=save
    )


if __name__ == "__main__":
    import argparse

    from .grasp_ingest import package

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("part_id")
    parser.add_argument("output", type=Path, help="fresh private directory")
    parser.add_argument(
        "--mesh", type=Path, help="metric solid CAD mesh or repaired STL"
    )
    parser.add_argument(
        "--spec",
        type=Path,
        help="material, mass, contact masks, placements and limits JSON",
    )
    parser.add_argument("--hand-mjcf", type=Path, help="right Dex3-1 compatible MJCF")
    parser.add_argument("--count", type=int)
    parser.add_argument("--seed", type=int, default=37)
    parser.add_argument("--geometry-only", action="store_true")
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(args.root.resolve()):
        parser.error("Choose an output outside the frozen release.")
    if (args.output / (args.part_id + ".json")).exists():
        parser.error("Use a fresh output directory.")
    spec = json.loads(args.spec.read_text()) if args.spec else {}
    if args.hand_mjcf:
        spec["hand_mjcf"] = str(args.hand_mjcf)
    if args.mesh:
        if not args.spec or "source_slot" not in spec:
            parser.error("Provide --spec including the allowed source_slot")
        spec["package"] = str(
            package(args.mesh, args.output / "cad", args.part_id, spec)
        )
    lib = generate(
        args.root,
        args.part_id,
        args.seed,
        args.count,
        spec=spec,
        save=args.output,
        validate=not args.geometry_only,
    )
    print(
        json.dumps(
            {
                k: lib[k]
                for k in (
                    "part_id",
                    "artifact_key",
                    "count",
                    "screened",
                    "closure_survivors",
                    "bench_budget",
                    "transport_qualified",
                )
            }
        )
    )
