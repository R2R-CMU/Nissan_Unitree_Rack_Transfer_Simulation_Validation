"""Offline geometry and dynamic hand test. No runtime object state is exported to the controller."""

import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

WRIST = "right_wrist_yaw_link"
NAMES = [
    "right_hand_" + finger + "_joint"
    for finger in [
        "thumb_0",
        "thumb_1",
        "thumb_2",
        "index_0",
        "index_1",
        "middle_0",
        "middle_1",
    ]
]


def T(R=None, p=None):
    if R is None:
        R = np.eye(3)
    if p is None:
        p = np.zeros(3)
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = R, p
    return m


def Tq(q):
    return T(Rot.from_quat(np.roll(q[3:], -1)).as_matrix(), q[:3])


def pose(matrix):
    return np.r_[matrix[:3, 3], np.roll(Rot.from_matrix(matrix[:3, :3]).as_quat(), 1)]


def nums(seq):
    return " ".join(f"{x:.13g}" for x in seq)


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def hand_hash(root, robot=None):
    root = Path(root)
    robot = Path(robot or root / "trial.xml")
    tree = ET.parse(robot)
    wrist = tree.find(f".//body[@name='{WRIST}']")
    h = hashlib.sha256(ET.tostring(wrist))
    for name in sorted({g.get("mesh") for g in wrist.iter("geom") if g.get("mesh")}):
        path = tree.find(f".//mesh[@name='{name}']").get("file")
        h.update((robot.parent / path).read_bytes())
    return h.hexdigest()


class Bench:
    """The hand from the released MJCF, driven by a six-axis force-limited fixture.
    Keep gravity, contacts, actuators, COM and solver settings. No support for the part.
    Bench-local X points into the rack, Y left, Z up. Origin is at the slot mouth center.
    """

    def __init__(self, root, pid, profile="parts", spec=None):
        self.root = root = Path(root)
        self.pid = pid
        self.profile = profile
        spec = spec or {}
        self.directory = Path(spec.get("package", root)) / profile / pid
        meta = self.meta = json.loads((self.directory / "properties.json").read_text())
        scene = json.loads((root / "scene.json").read_text())
        # spec rack_index: which rack to check against (default 0, the source rack; 1 = the destination racks)
        rack = scene["racks"][int(spec.get("rack_index", 0))]
        slots = [
            s
            for s in rack["slots"]
            if (
                s["id"] == spec["source_slot"]
                if "source_slot" in spec
                else s["part"] == pid
            )
        ]
        if not slots:
            raise ValueError("No supported slot specified")
        s = self.slot = slots[0]
        C = np.array(s["pos"])
        # placement quaternion: spec quat_wxyz, else the scene placement (destination slots have none: identity)
        pl = next((x for x in scene["placements"] if x["slot"] == s["id"]), None)
        quat = spec.get("quat_wxyz", pl["quat"] if pl else [1.0, 0.0, 0.0, 0.0])
        R = Rot.from_quat(np.roll(quat, -1)).as_matrix()
        v = np.fromfile(
            self.directory / "visual.stl",
            offset=84,
            dtype=[("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")],
        )
        self.verts = np.unique(v["v"].reshape(-1, 3), axis=0)
        self.triangles = v["v"].astype(float)
        self.normals = v["n"].astype(float)
        self.half = np.array(s["size"]) / 2
        u = self.verts @ R.T
        if np.any(np.ptp(u, axis=0) > 2 * self.half + 1e-5):
            raise ValueError("Part exceeds aperture or depth")
        floor = -self.half[2]
        g0 = [
            g
            for g in rack["geoms"]
            if s["id"] + "_sling" in g["name"] and g["size"][1] > 0.01
        ]
        if g0:
            floor = max(g["pos"][2] + 0.5 * g["size"][2] for g in g0) - C[2]
        self.initial = T(
            R,
            [
                spec.get("setback_m", 0.006) - min(u[:, 0]),
                0.0,
                floor + 0.0018 - min(u[:, 2]),
            ],
        )
        hand = Path(spec.get("hand_mjcf", root / "trial.xml"))
        xml = ET.parse(hand)
        world = ET.Element("mujoco")
        ET.SubElement(world, "compiler", angle="radian", inertiafromgeom="false")
        world.append(xml.find("option"))
        assets = ET.SubElement(world, "asset")
        w = ET.SubElement(world, "worldbody")
        # spec no_rack: no fixture geoms (the caller checks the rack in another model, e.g. the insert planner)
        for g in ([] if spec.get("no_rack") else rack["geoms"]):
            if not g.get("contact", True):
                continue
            p = np.asarray(g["pos"]) - C
            h = np.asarray(g["size"]) / 2
            # spec rack_full: keep every contact geom (the destination rest needs the shelf below the slot)
            if np.any(abs(p[1:]) - h[1:] > self.half[1:] + 0.08) and not spec.get("rack_full"):
                continue
            ET.SubElement(
                w,
                "geom",
                type="box",
                name=g["name"],
                size=nums(h),
                pos=nums(p),
                quat=nums(g["quat"]),
                contype="8",
                conaffinity="23",
                friction=".6 .003 .0002",
                solref=".006 1",
                solimp=".95 .99 .0005",
            )
        arm = xml.find(f".//body[@name='{WRIST}']")
        arm.remove(arm.find("joint"))
        arm.set("pos", "-.32 0 0")
        arm.insert(0, ET.Element("freejoint", name="wrist_axis"))
        for name in sorted({g.get("mesh") for g in arm.iter("geom") if g.get("mesh")}):
            e = xml.find(f".//mesh[@name='{name}']")
            e.set("file", str((hand.parent / e.get("file")).resolve()))
            assets.append(e)
        w.append(arm)
        # The released wrist excludes adjacent self collision. The independent
        # geometric screen checks for crossing digits before retention.
        body = ET.SubElement(
            w,
            "body",
            name="trim",
            pos=nums(self.initial[:3, 3]),
            quat=nums(pose(self.initial)[3:]),
        )
        ET.SubElement(body, "freejoint")
        body.append(ET.parse(self.directory / "drop.xml").find(".//inertial"))
        for i, f in enumerate(meta["collision_files"]):
            key = f"h{i}"
            ET.SubElement(
                assets,
                "mesh",
                name=key,
                file=str((self.directory / f).resolve()),
                inertia="shell",
            )
            ET.SubElement(
                body,
                "geom",
                name=key,
                type="mesh",
                mesh=key,
                contype="2",
                conaffinity="11",
                condim="4",
                density="0",
                friction=nums((spec.get("friction", 0.65), 0.002, 0.0001)),
                solref=".006 1",
                solimp=".95 .99 .0005",
            )
        ctrl = ET.SubElement(world, "actuator")
        for joint in NAMES:
            ctrl.append(xml.find(f".//motor[@joint='{joint}']"))
        for i in range(6):
            ET.SubElement(ctrl, "motor", joint="wrist_axis", gear=nums(np.eye(6)[i]))
        self.m = m = mj.MjModel.from_xml_string(ET.tostring(world, encoding="unicode"))
        self.d = d = mj.MjData(m)
        self.qi = np.array([m.joint(k).qposadr[0] for k in NAMES])
        self.vi = np.array([m.joint(k).dofadr[0] for k in NAMES])
        self.limits = np.array([m.joint(k).range for k in NAMES])
        self.body = m.body("trim").id
        self.hand = m.body(WRIST).id
        self.digit = np.array(
            [
                next(
                    (
                        i + 1
                        for i, f in enumerate(["thumb", "index", "middle"])
                        if f in m.body(k).name
                    ),
                    0,
                )
                for k in m.geom_bodyid
            ]
        )
        self.groups = np.where(
            m.geom_bodyid == self.body,
            5,
            np.where(m.geom_bodyid == 0, 0, np.maximum(1, self.digit + 1)),
        )
        self.mass = m.body_subtreemass[self.hand]
        self.hand_geoms = np.where(
            (self.groups > 0) & (self.groups < 5) & (m.geom_contype > 0)
        )[0]
        self.digit_pairs = [
            (i, j)
            for i in self.hand_geoms
            for j in self.hand_geoms
            if 2 <= self.groups[i] < self.groups[j]
        ]
        self.rack_pairs = [
            (i, j) for i in self.hand_geoms for j in np.where(self.groups == 0)[0]
        ]
        self.fmax = np.array([m.jnt_actfrcrange[m.joint(k).id, 1] for k in NAMES])
        if np.any(self.fmax <= 0):
            raise ValueError("Digit force limits must be finite and positive")
        self.nominal_arrays = {
            k: getattr(m, k).copy()
            for k in (
                "body_mass",
                "body_inertia",
                "body_ipos",
                "geom_friction",
                "geom_solref",
            )
        }
        self.curr = np.array(
            [m.geom("pad_" + k).id for k in ["thumb", "index", "middle"]]
        )
        self.qready = np.array([0.0, -0.66, -1.15, 0.02, 0.05, 0.02, 0.05])
        d.qpos[self.qi] = self.qready
        # Initialize by independently settling offline under the original gravity.
        self.update(np.array([-0.32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]), self.qready)
        self.rest = d.qpos.copy()
        self.T = Tq(d.qpos[-7:])

    def vary(
        self, mass_scale=1.0, com_m=(0.0, 0.0, 0.0), mu_scale=1.0, stiff_time_scale=1.0
    ):
        """Offline nuisance parameters. Reducing friction acts on both contacting materials."""
        m = self.m
        for field, arr in self.nominal_arrays.items():
            getattr(m, field)[:] = arr
        if not (0 < mu_scale <= 1):
            raise ValueError("No friction inflation")
        m.body_mass[self.body] *= mass_scale
        m.body_inertia[self.body] *= mass_scale
        m.body_ipos[self.body] += com_m
        affect = self.groups > 0
        m.geom_friction[affect] *= mu_scale
        m.geom_solref[affect, 0] *= stiff_time_scale
        mj.mj_setConst(m, self.d)
        self.settle()

    def gap(self, pairs, distance=0.030):
        return min(
            mj.mj_geomDistance(self.m, self.d, i, j, distance, None) for i, j in pairs
        )

    def update(self, wrist, q):
        self.d.qpos[:7] = wrist
        self.d.qpos[self.qi] = q
        mj.mj_fwdPosition(self.m, self.d)

    def step(self, p, q):
        m, d = self.m, self.d
        d.ctrl[:7] = 10 * (q - d.qpos[self.qi]) - 0.12 * d.qvel[self.vi]
        d.ctrl[7:10] = np.clip(
            18000 * (p[:3] - d.qpos[:3])
            - 105 * d.qvel[:3]
            + np.array([0, 0, 9.81 * self.mass]),
            -90,
            90,
        )
        dv = np.empty(3)
        mj.mju_subQuat(dv, p[3:], d.qpos[3:7])
        d.ctrl[10:] = np.clip(75 * dv - 0.4 * d.qvel[3:6], -5, 5)
        mj.mj_step(m, d)

    def settle(self):
        d = self.d
        mj.mj_resetData(self.m, d)
        d.qpos[self.qi] = self.qready
        p = d.qpos[:7].copy()
        for k in range(1600):
            self.step(p, self.qready)
        assert np.isfinite(d.qpos).all() and not any(v.number for v in d.warning)
        self.T = Tq(d.qpos[-7:])
        self.rest = d.qpos.copy()
        return self.T

    def hits(self):
        contacts = self.d.contact
        x, y = self.groups[contacts.geom].T
        small = np.minimum(x, y)
        big = np.maximum(x, y)
        return small, big


def run(
    b,
    c,
    offset=(0, 0, 0),
    roll=0.0,
    extract=0.100,
    lift=0.005,
    debug=False,
    delay_ms=0,
    partial=False,
):
    """Controlled withdrawal in an offline test rig. The object remains free throughout."""
    m, d = b.m, b.d
    H = b.T @ np.asarray(c["T_part_hand"])
    H[:3, 3] += offset
    H[:3, :3] = Rot.from_rotvec([roll, 0, 0]).as_matrix() @ H[:3, :3]
    h = pose(H)
    pre = h.copy()
    pre[0] -= c["approach_m"]
    up = h.copy()
    up[2] += lift
    away = up.copy()
    away[0] -= extract
    q, r = [np.array([c[k][j] for j in NAMES]) for k in ["open", "close"]]
    if partial:
        sling = b.slot["mode"] == "hang"
        pre = h.copy()
        pre[0] -= 0.110 if sling else 0.085
        up = h.copy()
        up[2] += 0.014 if sling else 0.004
        if sling:
            up[3:] = pose(
                T(Rot.from_rotvec([0.0, -0.05, 0.0]).as_matrix() @ H[:3, :3])
            )[3:]
        away = up.copy()
        away[0] -= 0.115 if sling else 0.085
        if sling:
            away[1] += 0.006
    mj.mj_resetData(m, d)
    d.qpos[:] = b.rest
    d.qpos[:7] = pre
    d.qpos[b.qi] = q
    mj.mj_forward(m, d)
    slip = np.zeros(3)
    theta = 0.0
    opposed = False
    contacts = 0
    phase = "initial"
    max_load = np.zeros(7)
    saturated = np.zeros(7)
    steps = 0
    peak_moment = 0.0
    min_gap = 0.030
    max_slip = 0.0
    max_angle = 0.0
    support_samples = 0
    hold_samples = 0
    from collections import deque

    delayed = deque([(pre, q)] * int(delay_ms))
    hist = []
    force = np.zeros(6)
    ft = []
    bad = set()
    picked = False
    schedule = [
        ("approach", 350, pre, h, q, q),
        ("close", 250, h, h, q, r),
        ("lift", 200, h, up, r, r),
        ("draw", round(150 + extract * 2000), up, away, r, r),
        ("hold", 180, away, away, r, r),
    ]
    if partial:
        schedule = [
            ("approach", 1150, pre, h, q, q),
            ("close", 520, h, h, q, r),
            ("confirm", 220, h, h, r, r),
            ("lift", 600, h, up, r, r),
            ("draw", 950, up, away, r, r),
            ("hold", 420, away, away, r, r),
        ]
    for phase, duration, p0, p1, q0, q1 in schedule:
        v = np.linspace(0, 1, duration)
        v = v * v * (3.0 - 2.0 * v)
        for k, (p, ctrl) in enumerate(
            zip(p0 + v[:, None] * (p1 - p0), q0 + v[:, None] * (q1 - q0))
        ):
            if partial:
                p[3:] /= np.linalg.norm(p[3:])
            delayed.append((p, ctrl))
            b.step(*delayed.popleft())
            load = np.abs(d.qfrc_actuator[b.vi]) / b.fmax
            max_load = np.maximum(max_load, load)
            saturated += load >= 0.999
            steps += 1
            peak_moment = max(peak_moment, float(np.linalg.norm(d.ctrl[10:])))
            if k % 20 == 0:
                min_gap = min(min_gap, b.gap(b.digit_pairs, 0.002))
            if min_gap < -0.0001:
                bad.add("finger-crossing")
            if k % 5 == 0:
                a, z = b.hits()
                invalid = (a == 0) & (z != 5)
                if invalid.any():
                    bad.add("rack")
                if (a == 1).any():
                    bad.add("palm")
                if phase == "hold":
                    hold_samples += 1
                    support_samples += int(((a == 0) & (z == 5)).any())
                if phase in ("lift", "draw", "hold"):
                    contacts += 1
                    digits = set(a[a > 0])
                    grip = 2 in digits and (3 in digits or 4 in digits)
                    opposed += int(grip)
                    if k % 25 == 0:
                        f = [0.0, 0.0, 0.0]
                        for i in np.flatnonzero(a >= 2):
                            mj.mj_contactForce(m, d, i, force)
                            f[a[i] - 2] += float(force[0])
                        ft.append(f)
                    slip = (d.qpos[-7:-4] - b.T[:3, 3]) - (d.qpos[:3] - h[:3])
                    theta = float(
                        np.linalg.norm(
                            (
                                Rot.from_quat(np.roll(d.qpos[-4:], -1))
                                * Rot.from_matrix(b.T[:3, :3]).inv()
                            ).as_rotvec()
                        )
                    )
                    max_slip = max(max_slip, float(np.linalg.norm(slip)))
                    max_angle = max(max_angle, theta)
                    if phase == "lift" and k >= duration - 10:
                        picked = grip and np.linalg.norm(slip) < 0.01
                    if not debug and (np.linalg.norm(slip) > 0.04 or theta > 0.33):
                        bad.add("lost")
                        break
            if debug and k % 50 == 0:
                print(
                    phase,
                    k,
                    np.round(d.qpos[:3] * 1000),
                    np.round((d.qpos[-7:-4] - b.T[:3, 3]) * 1000, 2),
                    "slip",
                    np.round(slip * 1000, 2),
                    round(theta, 2),
                    a,
                    z,
                    "|",
                    np.round(d.qpos[b.qi], 2),
                    np.round(ft[-1], 1) if ft else "",
                )
        hist.append([phase, list(np.round(slip * 1000, 3)), round(theta, 5)])
        if bad and not debug:
            break
    if not np.isfinite(d.qpos).all() or any(w.number for w in d.warning):
        bad.add("solver")
    if max_slip > 0.015 or max_angle > 0.15:
        bad.add("slip")
    if (saturated / max(steps, 1)).max() > 0.15:
        bad.add("torque-saturation")
    if peak_moment > 5:
        bad.add("wrist-moment")
    if support_samples and not partial:
        bad.add("rack-supported")
    if not partial and phase == "hold":
        final = Tq(d.qpos[-7:])
        if np.max(b.verts @ final[0, :3] + final[0, 3]) >= 0:
            bad.add("not-clear")
    travel = b.T[0, 3] - d.qpos[-7]
    if partial and travel < 0.8 * (h[0] - away[0]):
        bad.add("short-draw")
    if phase != "hold" or hold_samples < 35:
        bad.add("incomplete")
    rate = opposed / max(contacts, 1)
    if rate < 0.9:
        bad.add("opposition")
    return {
        "id": c["id"],
        "phase": phase,
        "draw_m": round(float(travel), 6),
        "protocol": "partial" if partial else "full",
        "lift_opposition": bool(picked),
        "digit_gap_lower_mm": round(float(min_gap) * 1000, 3),
        "peak_load_fraction": max_load.round(4).tolist(),
        "saturation_fraction": (saturated / max(steps, 1)).round(4).tolist(),
        "peak_moment_Nm": round(peak_moment, 4),
        "peak_slip_mm": round(max_slip * 1000, 3),
        "peak_angle_rad": round(max_angle, 4),
        "rack_support_fraction": round(support_samples / hold_samples, 4)
        if hold_samples
        else None,
        "failure": sorted(bad),
        "passed": not bad,
        "slip_mm": np.round(slip * 1000, 3).tolist(),
        "rotation_rad": round(theta, 4),
        "opposition": round(rate, 4),
        "pad_group_mean_force_N": np.round(np.mean(ft, axis=0), 3).tolist()
        if ft
        else None,
        "hist": hist,
    }
