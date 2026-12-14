"""Walk-out regrasp primitive on the floating-hand fixture (simulation only).

One continuous trial, with no reset and no prescribed object motion:
  pull by d1 (library front-end pinch, rear on the shelf) -> release -> retract ->
  observe (truth plus seeded noise) -> regrasp from the estimate near the COM ->
  complete withdrawal -> hold 7 s -> carry to a destination opening -> insert until
  the COM is over its shelf -> release -> fingertip push (library front-end pinch)
  to full depth.

Frame conventions follow grasp_bench.Bench: X into the rack, Y left, Z up, origin at
the source slot mouth centre. T_world_hand = T_world_part @ T_part_hand, so the hand
pose in the part frame is inv(T_part) @ T_hand. The destination rack is placed in the
same MuJoCo model at its true offset. Only the wrist and fingers are driven.

Controller-side code (candidate banks, estimates) takes CAD, the candidate library
and the observed pose only. Truth is read by Trace (evaluator) and Fixture.part_T().

grasp_bench.py and grasps.py are imported, not edited. Their hashes are part of the
library artifact keys.
"""

import argparse
import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .grasp_bench import NAMES, WRIST, Bench, T, Tq, pose
from .grasp_pinch import _inverse
from .grasps import _screen

RELEASE_IMPRATIO = 5.0
STICK_IMPRATIO = 50.0
DRIFT_MM = 5.0
DRIFT_DEG = 3.0
HOLD_STEPS = 7000
COM_SHELF_MIN = 0.0  # m, COM over the shelf front edge (x = 0) after the pull
COM_INS_MIN = 0.03  # m, COM over the destination shelf at release
SEAT_TOL_MM = 5.0
SEAT_TOL_DEG = 3.0
LOST_MM = 20.0
LOST_DEG = 0.2 * 180 / np.pi  # 0.2 rad


def _wxyz_pose(T4):
    return pose(T4)


class Fixture(Bench):
    """Bench-compatible fixture: source rack, optional destination rack, free part, free wrist."""

    def __init__(
        self,
        root,
        pid,
        src_id,
        dst_id=None,
        profile="parts",
        setback=0.006,
        impratio=RELEASE_IMPRATIO,
        package=None,
        hand_mjcf=None,
    ):
        self.root = root = Path(root)
        self.pid = pid
        self.profile = profile
        self.directory = Path(package or root) / profile / pid
        meta = self.meta = json.loads((self.directory / "properties.json").read_text())
        scene = json.loads((root / "scene.json").read_text())
        src_rack, dst_rack = scene["racks"][0], scene["racks"][1]
        s = self.slot = next(x for x in src_rack["slots"] if x["id"] == src_id)
        if s["part"] != pid:
            raise ValueError("Slot does not accept this part")
        self.dest = None
        if dst_id is not None:
            self.dest = next(x for x in dst_rack["slots"] if x["id"] == dst_id)
            if pid not in self.dest.get("compatible", [self.dest["part"]]):
                raise ValueError("Destination does not accept this part")
        self.src_id = src_id
        self.dst_id = dst_id
        pl = next(x for x in scene["placements"] if x["slot"] == src_id)
        R = Rot.from_quat(np.roll(pl["quat"], -1)).as_matrix()
        v = np.fromfile(
            self.directory / "visual.stl",
            offset=84,
            dtype=[("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")],
        )
        self.verts = np.unique(v["v"].reshape(-1, 3), axis=0)
        self.half = np.array(s["size"]) / 2
        u = self.verts @ R.T
        if np.any(np.ptp(u, axis=0) > 2 * self.half + 1e-5):
            raise ValueError("Part exceeds aperture or depth")
        self.R = R
        C_src = np.array(s["pos"])
        self.C_src = C_src
        # Engine placement pose (the seat used by trimstack.engine), pulled by d = 0.006 - setback.
        shift = 0.006 - setback
        self.initial = T(R, np.array(pl["pos"]) - np.array([shift, 0.0, 0.0]) - C_src)
        self.com_offset = np.array(meta.get("com_m", [0.0, 0.0, 0.0]))
        self.dest_fit = True
        self.dest_seat = None
        if self.dest is not None:
            half_d = np.array(self.dest["size"]) / 2
            u_d = self.verts @ R.T
            self.dest_fit = bool(np.all(np.ptp(u_d, axis=0) <= 2 * half_d + 1e-5))
            self.dest_seat = self._seat(self.dest, dst_rack["geoms"], 0.006, C_src, R)

        hand = Path(hand_mjcf or root / "trial.xml")
        xml = ET.parse(hand)
        opt = xml.find("option")
        opt.set("impratio", str(impratio))
        world = ET.Element("mujoco")
        ET.SubElement(world, "compiler", angle="radian", inertiafromgeom="false")
        world.append(opt)
        assets = ET.SubElement(world, "asset")
        w = ET.SubElement(world, "worldbody")
        self._rack_boxes(w, src_rack["geoms"], s, C_src)
        ET.SubElement(
            w,
            "geom",
            type="plane",
            name="floor",
            size="6 6 .1",
            pos=_nums([0.0, 0.0, -C_src[2]]),
            contype="8",
            conaffinity="23",
            friction=".9 .005 .001",
        )
        if self.dest is not None:
            self._rack_boxes(w, dst_rack["geoms"], self.dest, C_src)
        arm = xml.find(f".//body[@name='{WRIST}']")
        arm.remove(arm.find("joint"))
        arm.set("pos", "-.32 0 .5")  # parked above the part; a -x/0 park overlaps a pulled part
        arm.insert(0, ET.Element("freejoint", name="wrist_axis"))
        for name in sorted({g.get("mesh") for g in arm.iter("geom") if g.get("mesh")}):
            e = xml.find(f".//mesh[@name='{name}']")
            e.set("file", str((hand.parent / e.get("file")).resolve()))
            assets.append(e)
        w.append(arm)
        body = ET.SubElement(
            w,
            "body",
            name="trim",
            pos=_nums(self.initial[:3, 3]),
            quat=_nums(pose(self.initial)[3:]),
        )
        ET.SubElement(body, "freejoint")
        part_props = next(x for x in scene["parts"] if x["id"] == pid)
        I = np.array(part_props["inertia_kg_m2"])
        ET.SubElement(
            body,
            "inertial",
            pos=_nums(part_props["com_m"]),
            mass=str(part_props["mass_kg"]),
            fullinertia=_nums(I[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]),
        )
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
                friction=_nums((0.65, 0.002, 0.0001)),
                solref=".006 1",
                solimp=".95 .99 .0005",
            )
        ctrl = ET.SubElement(world, "actuator")
        for joint in NAMES:
            ctrl.append(xml.find(f".//motor[@joint='{joint}']"))
        for i in range(6):
            ET.SubElement(ctrl, "motor", joint="wrist_axis", gear=_nums(np.eye(6)[i]))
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
        self.floor_id = m.geom("floor").id
        self.qready = np.array([0.0, -0.66, -1.15, 0.02, 0.05, 0.02, 0.05])
        d.qpos[self.qi] = self.qready
        self.update(np.array([-0.32, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0]), self.qready)
        self.settle()
        self.rest = d.qpos.copy()
        self.T = Tq(d.qpos[-7:])

    # Geometry -------------------------------------------------------------

    def _seat(self, slot, geoms, setback, C_src, R):
        """Resting part pose in the slot, expressed in the source bench frame."""
        C = np.array(slot["pos"])
        u = self.verts @ R.T
        half = np.array(slot["size"]) / 2
        floor = -half[2]
        g0 = [
            g
            for g in geoms
            if slot["id"] + "_sling" in g["name"] and g["size"][1] > 0.01
        ]
        if g0:
            floor = max(g["pos"][2] + 0.5 * g["size"][2] for g in g0) - C[2]
        p = np.array([setback - min(u[:, 0]), 0.0, floor + 0.0018 - min(u[:, 2])])
        return T(R, p + (C - C_src))

    def _rack_boxes(self, w, geoms, slot, C_src):
        C = np.array(slot["pos"])
        half = np.array(slot["size"]) / 2
        for g in geoms:
            if not g.get("contact", True):
                continue
            p = np.asarray(g["pos"]) - C
            h = np.asarray(g["size"]) / 2
            # All contact geoms of the rack, as build.add_rack writes them for the engine.
            ET.SubElement(
                w,
                "geom",
                type="box",
                name=g["name"],
                size=_nums(h),
                pos=_nums(np.asarray(g["pos"]) - C_src),
                quat=_nums(g["quat"]),
                contype="8",
                conaffinity="23",
                friction=".6 .003 .0002",
                solref=".006 1",
                solimp=".95 .99 .0005",
            )

    # State ----------------------------------------------------------------

    def part_T(self):
        return Tq(self.d.qpos[-7:])

    def hand_T(self):
        return Tq(self.d.qpos[:7])

    def com_world(self):
        return np.array(self.d.xipos[self.body])

    def tilt_deg(self):
        return float(np.degrees(Rot.from_matrix(self.part_T()[:3, :3] @ self.R.T).magnitude()))


def _nums(seq):
    return " ".join(f"{x:.13g}" for x in np.asarray(seq, dtype=float).ravel())


# Evaluator ------------------------------------------------------------------


class Trace:
    """Truth-side monitor. Reads contacts and poses for scoring only."""

    def __init__(self, F):
        self.F = F
        self.n = 0
        self.stage = "init"
        self.bad = set()  # flags for the current stage
        self.history = []  # (stage, flags)
        self.grip_n = 0
        self.opp_n = 0
        self.rack_hits = 0
        self.ref = None  # hand-in-part pose at grip closure
        self.drift_t = 0.0  # max since closure
        self.drift_r = 0.0
        self.hold_ref = None
        self.hold_t = 0.0
        self.hold_r = 0.0
        self.lost_stage = None
        self.floor_hits = 0
        self.cum_ref = None  # closure reference, never reset by stage transitions
        self.cum_t = 0.0
        self.cum_r = 0.0

    def begin(self, stage):
        self.history.append((self.stage, sorted(self.bad)))
        self.stage = stage
        self.bad = set()
        self.grip_n = self.opp_n = 0

    def flush(self):
        self.history.append((self.stage, sorted(self.bad)))

    def check(self, grip=False, hold=False):
        self.n += 1
        if self.n % 5:
            return
        F = self.F
        a, z = F.hits()
        if ((a == 0) & (z != 5)).any():
            self.bad.add("rack")
            self.rack_hits += 1
        if ((a == 1) & (z == 5)).any():
            self.bad.add("palm")
        ct = F.d.contact
        fl = F.floor_id
        on_floor = ((ct.geom[:, 0] == fl) & (F.groups[ct.geom[:, 1]] == 5)) | (
            (ct.geom[:, 1] == fl) & (F.groups[ct.geom[:, 0]] == 5)
        )
        if on_floor.any():
            self.bad.add("floor")
            self.floor_hits += 1
        if not grip:
            return
        digits = set(a[(z == 5) & (a > 0)])
        self.grip_n += 1
        self.opp_n += int(2 in digits and (3 in digits or 4 in digits))
        W = np.linalg.inv(F.part_T()) @ F.hand_T()
        if self.ref is not None:
            dt = float(np.linalg.norm(W[:3, 3] - self.ref[:3, 3]))
            dr = float(np.linalg.norm(Rot.from_matrix(self.ref[:3, :3].T @ W[:3, :3]).as_rotvec()))
            self.drift_t = max(self.drift_t, dt)
            self.drift_r = max(self.drift_r, dr)
            if dt * 1000 > LOST_MM or dr > LOST_DEG * np.pi / 180:
                self.bad.add("lost")
                if self.lost_stage is None:
                    self.lost_stage = self.stage
        if self.cum_ref is not None:
            W2 = np.linalg.inv(F.part_T()) @ F.hand_T()
            self.cum_t = max(self.cum_t, float(np.linalg.norm(W2[:3, 3] - self.cum_ref[:3, 3])))
            self.cum_r = max(self.cum_r, float(np.linalg.norm(Rot.from_matrix(self.cum_ref[:3, :3].T @ W2[:3, :3]).as_rotvec())))
        if hold and self.hold_ref is not None:
            self.hold_t = max(self.hold_t, float(np.linalg.norm(W[:3, 3] - self.hold_ref[:3, 3])))
            self.hold_r = max(
                self.hold_r, float(np.linalg.norm(Rot.from_matrix(self.hold_ref[:3, :3].T @ W[:3, :3]).as_rotvec()))
            )

    def opposition(self):
        return self.opp_n / max(self.grip_n, 1)


def _segment(F, tr, n, p0, p1, q0, q1, grip=False, hold=False):
    v = np.linspace(0, 1, n)
    v = v * v * (3.0 - 2.0 * v)
    if np.dot(p0[3:], p1[3:]) < 0:
        p1 = p1.copy()
        p1[3:] *= -1
    for k in range(n):
        p = p0 + v[k] * (p1 - p0)
        p = p.copy()
        p[3:] /= np.linalg.norm(p[3:])
        F.step(p, q0 + v[k] * (q1 - q0))
        tr.check(grip=grip, hold=hold)
    return p


def _qarr(c, key):
    return np.array([c[key][j] for j in NAMES])


def _shift(h, dx):
    h = h.copy()
    h[0] += dx
    return h


def observe(true_T, rng):
    """Estimate of the part pose from the head camera stand-in: +-3 mm, +-1 deg per axis."""
    dp = rng.uniform(-0.003, 0.003, 3)
    dr = rng.uniform(-np.radians(1.0), np.radians(1.0), 3)
    est = np.eye(4)
    est[:3, :3] = Rot.from_rotvec(dr).as_matrix() @ true_T[:3, :3]
    est[:3, 3] = true_T[:3, 3] + dp
    return est


def seated_error(Tp, seat):
    dp = (Tp[:3, 3] - seat[:3, 3]) * 1000
    rot = Rot.from_matrix(Tp[:3, :3] @ seat[:3, :3].T).as_rotvec()
    return {
        "pos_mm": round(float(np.linalg.norm(dp)), 3),
        "tilt_deg": round(float(np.degrees(np.linalg.norm(rot))), 3),
    }


# Trial ----------------------------------------------------------------------


def run_trial(F, pull, reg, push, d1, seed, clear_m, direct=False, first_pose="observed"):
    """One continuous trial. F is a fresh source Fixture with the part at rest in its slot."""
    tr = Trace(F)
    rng = np.random.default_rng(seed)
    out = {"stages": {}, "notes": {}}
    part0 = F.part_T()
    est_first = observe(part0, rng)  # always draw first so later observations pair across modes
    if first_pose == "cad":
        est0 = F.initial  # work-order seat pose (no sag); a documented alternative
    else:
        est0 = est_first  # head-camera stand-in, as the engine does (not truth)
    h = _wxyz_pose(est0 @ np.asarray(pull["T_part_hand"]))
    pre = h.copy()
    pre[0] -= pull.get("approach_m", 0.08)
    qo, qc = _qarr(pull, "open"), _qarr(pull, "close")
    F.d.qpos[:7] = pre
    F.d.qpos[F.qi] = qo
    mj.mj_forward(F.m, F.d)

    tr.begin("approach")
    _segment(F, tr, 1150, pre, h, qo, qo)
    tr.begin("grasp")
    _segment(F, tr, 520, h, h, qo, qc, grip=True)
    tr.opp_n = tr.grip_n = 0  # gate on the settled 220-step window only
    _segment(F, tr, 220, h, h, qc, qc, grip=True)
    tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()
    if direct:
        # Mode (b): COM-near grasp reachable from the start. No pull, no regrasp.
        out["stages"]["grasp"] = {"pass": not tr.bad, "opposition": round(tr.opposition(), 4)}
        if tr.bad or tr.opposition() < 0.9:
            return _finish(out, tr, F, "grasp")
        hr, qc_r, end = h, qc, h
    else:
        tr.begin("pull")
        end = _shift(h, -d1)
        _segment(F, tr, int(1000 * d1 / 0.15) + 300, h, end, qc, qc, grip=True)
        com = F.com_world()
        stage = {"com_x_m": round(float(com[0]), 4), "tilt_deg": round(F.tilt_deg(), 3),
                 "opposition": round(tr.opposition(), 4), "pass": not tr.bad and com[0] >= COM_SHELF_MIN}
        out["stages"]["pull"] = {**stage, "pass": bool(stage["pass"])}
        if not stage["pass"]:
            return _finish(out, tr, F, "pull")

        tr.begin("release")
        _segment(F, tr, 400, end, end, qc, qo)
        tr.begin("retract")
        retract = _shift(end, -0.10)
        _segment(F, tr, 700, end, retract, qo, qo)
        out["stages"]["retract"] = {"pass": not tr.bad, "com_x_m": round(float(F.com_world()[0]), 4)}
        if tr.bad:
            return _finish(out, tr, F, "retract")

        true_T = F.part_T()
        est_T = observe(true_T, rng)
        out["notes"]["observe_err"] = _obs_err(true_T, est_T)

        tr.begin("regrasp")
        tr.ref = None
        hr = _wxyz_pose(est_T @ np.asarray(reg["T_part_hand"]))
        pre_r = hr.copy()
        pre_r[0] -= reg.get("approach_m", 0.08)
        qo_r, qc_r = _qarr(reg, "open"), _qarr(reg, "close")
        _segment(F, tr, 1200, retract, pre_r, qo, qo_r)
        _segment(F, tr, 700, pre_r, hr, qo_r, qo_r)
        _segment(F, tr, 520, hr, hr, qo_r, qc_r, grip=True)
        tr.opp_n = tr.grip_n = 0  # opposition gate counts the settled confirm window only
        _segment(F, tr, 220, hr, hr, qc_r, qc_r, grip=True)
        tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()
        out["stages"]["regrasp"] = {"opposition": round(tr.opposition(), 4), "pass": bool(not tr.bad and tr.opposition() >= 0.9)}
        if tr.bad or tr.opposition() < 0.9:
            return _finish(out, tr, F, "regrasp")

    tr.begin("withdraw")
    rem = max(clear_m - d1, 0.0)
    tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()
    tr.drift_t = tr.drift_r = 0.0
    hend = _shift(hr, -rem)
    _segment(F, tr, int(1000 * rem / 0.15) + 300, hr, hend, qc_r, qc_r, grip=True)
    out["stages"]["full_draw"] = {"pass": not tr.bad, "rem_m": round(rem, 4), "opposition": round(tr.opposition(), 4),
                                  "com_x_m": round(float(F.com_world()[0]), 4)}
    if tr.bad or tr.opposition() < 0.9:
        return _finish(out, tr, F, "full_draw")

    tr.begin("hold")
    tr.hold_ref = np.linalg.inv(F.part_T()) @ F.hand_T()
    tr.hold_t = tr.hold_r = 0.0
    _segment(F, tr, HOLD_STEPS, hend, hend, qc_r, qc_r, grip=True, hold=True)
    hold = {
        "drift_hold_mm": round(tr.hold_t * 1000, 3),
        "drift_hold_deg": round(float(np.degrees(tr.hold_r)), 3),
        "drift_closure_mm": round(tr.drift_t * 1000, 3),
        "drift_closure_deg": round(float(np.degrees(tr.drift_r)), 3),
        "opposition": round(tr.opposition(), 4),
        "rack_hits": tr.rack_hits,
    }
    hold["pass"] = (
        not tr.bad
        and hold["drift_hold_mm"] <= DRIFT_MM
        and hold["drift_hold_deg"] <= DRIFT_DEG
        and hold["drift_closure_mm"] <= DRIFT_MM
        and hold["drift_closure_deg"] <= DRIFT_DEG
    )
    out["stages"]["hold"] = hold
    if tr.bad or not hold["pass"]:
        return _finish(out, tr, F, "hold")
    if F.dest is None:
        return _finish(out, tr, F, "no-destination")
    if not F.dest_fit:
        return _finish(out, tr, F, "destination-aperture")
    return _insert(F, tr, out, pull, push, qc_r, rng)


def _insert(F, tr, out, pull, push, qc_r, rng):
    """Carry, insert, release, then fingertip push. Held relative pose is fixed."""
    seat = F.dest_seat
    est = observe(F.part_T(), rng)
    rel = np.linalg.inv(est) @ F.hand_T()  # hand in part frame, from the estimate
    uv = F.verts @ F.R.T
    ext = float(np.ptp(uv[:, 0]))
    seat_min_x = float(seat[0, 3] + uv[:, 0].min())
    entry = seat.copy()
    entry[0, 3] += (-(ext + 0.05)) - seat_min_x  # rear end 50 mm outside the mouth
    tr.begin("carry")
    tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()  # evaluator baseline from truth
    tr.drift_t = tr.drift_r = 0.0
    h0 = _wxyz_pose(F.hand_T())
    h1 = _wxyz_pose(entry @ rel)
    _segment(F, tr, 3000, h0, h1, qc_r, qc_r, grip=True)
    out["stages"]["carry"] = {"pass": not tr.bad}
    if tr.bad:
        return _finish(out, tr, F, "carry")

    tr.begin("insert")
    est_ins = observe(F.part_T(), rng)
    com_est = float((est_ins[:3, 3] + est_ins[:3, :3] @ F.com_offset)[0])
    dx = max(0.0, COM_INS_MIN - com_est)
    ins = entry.copy()
    ins[0, 3] += dx
    _segment(F, tr, int(1000 * dx / 0.25) + 300, _wxyz_pose(entry @ rel), _wxyz_pose(ins @ rel), qc_r, qc_r, grip=True)
    com_ins = float(F.com_world()[0])
    out["stages"]["insert"] = {"pass": (not tr.bad) and com_ins >= COM_INS_MIN - 0.005, "com_x_m": round(com_ins, 4)}
    if not out["stages"]["insert"]["pass"]:
        return _finish(out, tr, F, "insert")

    tr.begin("release-dest")
    _segment(F, tr, 400, _wxyz_pose(ins @ rel), _wxyz_pose(ins @ rel), qc_r, _qarr(push, "open"), grip=False)
    tr.begin("settle-dest")
    _segment(F, tr, 1000, _wxyz_pose(F.hand_T()), _wxyz_pose(F.hand_T()), _qarr(push, "open"), _qarr(push, "open"))
    stable = F.part_T()[2, 3] > seat[2, 3] - 0.01 and F.com_world()[0] >= 0.0
    out["stages"]["release_dest"] = {"pass": bool(stable) and not tr.bad, "com_x_m": round(float(F.com_world()[0]), 4)}
    if not out["stages"]["release_dest"]["pass"]:
        return _finish(out, tr, F, "release_dest")

    tr.begin("push")
    est_T = observe(F.part_T(), rng)
    hp = _wxyz_pose(est_T @ np.asarray(push["T_part_hand"]))
    push_len = max(0.0, float(seat[0, 3] - est_T[0, 3]))
    pre_p = hp.copy()
    pre_p[0] -= push.get("approach_m", 0.08)
    qo_p, qc_p = _qarr(push, "open"), _qarr(push, "close")
    _segment(F, tr, 1200, _wxyz_pose(F.hand_T()), pre_p, qo_p, qo_p)
    _segment(F, tr, 700, pre_p, hp, qo_p, qo_p)
    tr.ref = None
    _segment(F, tr, 520, hp, hp, qo_p, qc_p, grip=True)
    tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()
    tr.drift_t = tr.drift_r = 0.0
    _segment(F, tr, int(1000 * push_len / 0.12) + 500, hp, _shift(hp, push_len), qc_p, qc_p, grip=True)
    err = seated_error(F.part_T(), seat)
    out["stages"]["push"] = {
        "pass": (not tr.bad) and err["pos_mm"] <= SEAT_TOL_MM and err["tilt_deg"] <= SEAT_TOL_DEG,
        "push_m": round(push_len, 4),
        **err,
        "opposition": round(tr.opposition(), 4),
    }
    return _finish(out, tr, F, None)


def _obs_err(true_T, est_T):
    dp = (est_T[:3, 3] - true_T[:3, 3]) * 1000
    dr = np.degrees(Rot.from_matrix(est_T[:3, :3] @ true_T[:3, :3].T).magnitude())
    return {"pos_mm": round(float(np.linalg.norm(dp)), 3), "rot_deg": round(float(dr), 3)}


def _finish(out, tr, F, stopped_at):
    tr.flush()
    out["stop_at"] = stopped_at
    out["flags_by_stage"] = [[s, f] for s, f in tr.history if f]
    out["lost_stage"] = tr.lost_stage
    out["com_x_end_m"] = round(float(F.com_world()[0]), 4)
    return out


# Regrasp candidate banks (controller-side geometry at the pulled pose) --------


def pulled_fixture(root, pid, slot, d1, profile="parts", package=None):
    return Fixture(root, pid, slot, None, profile, setback=0.006 - d1, package=package)


def com_targets(F, kind, offsets=(-0.05, 0.0, 0.05), x_abs_mm=None):
    """Pad target pairs (thumb first) at COM-region sections of the pulled part."""
    com = F.com_world()
    v = 1000 * (F.verts @ F.part_T()[:3, :3].T + F.part_T()[:3, 3])
    rt, rf = 1000 * F.m.geom_size[F.curr[:2], 0]
    targets = []
    for dxo in (offsets if x_abs_mm is None else (None,)):
        xc = round(float(com[0]) * 1000 + dxo * 1000) if x_abs_mm is None else round(float(x_abs_mm))
        slab = v[abs(v[:, 0] - xc) <= 2.1]
        if len(slab) < 8:
            continue
        # Section height: the median of the surface points in this slab (not the COM height).
        zc = round(float(np.median(slab[:, 2])))
        patch = slab[abs(slab[:, 2] - zc) <= 2.1]
        if len(patch) < 8:
            continue
        lo, hi = patch[:, 1].min(), patch[:, 1].max()
        if kind == "pinch":
            if not 5 < hi - lo < 180:
                continue
            for sign, high, low in ((1, hi, lo), (-1, lo, hi)):
                yt = 2 * np.round((high + sign * (rt + 3)) / 2)
                yf = 2 * np.round((low - sign * (rf + 3)) / 2)
                targets.append(0.001 * np.array([[xc - 2, yt, zc], [xc - 6, yf, zc + 1]]))
        elif kind == "cradle":
            zt = patch[:, 2].max() + rt + 3
            zb = patch[:, 2].min() - rf - 3
            ym = 2 * np.round((lo + hi) / 4)
            targets.append(0.001 * np.array([[xc, ym, zt], [xc, ym, zb]]))
    return targets


def build_bank(F, kind, seeds=(113, 783), max_per_target=2, x_abs_mm=None):
    """Inverse search over COM-region targets, screened by the released rack geometry."""
    bank, rejects = [], {}
    inv = np.linalg.inv(F.part_T())
    for j, target in enumerate(com_targets(F, kind, x_abs_mm=x_abs_mm)):
        for seed in seeds:
            h, q, _ = _inverse(F, target, seed)
            for digit in (0, 1):
                shut = q.copy()
                shut[1:3] -= 0.22
                shut[3 + 2 * digit : 5 + 2 * digit] += 0.25
                shut = np.clip(shut, F.limits[:, 0], F.limits[:, 1])
                checked = _screen(F, h, q, shut)
                if isinstance(checked, str):
                    rejects[checked] = rejects.get(checked, 0) + 1
                    continue
                grade, hits = checked
                names = ["thumb", "index", "middle"]
                bank.append(
                    {
                        "id": f"{F.pid}-{kind}-{j}-{seed}-{digit}",
                        "T_part_hand": (inv @ Tq(h)).tolist(),
                        "open": dict(zip(NAMES, q.tolist(), strict=True)),
                        "close": dict(zip(NAMES, shut.tolist(), strict=True)),
                        "quality": float(grade),
                        "approach_m": 0.08,
                        "contacts": [
                            {
                                "digit": names[i - 2],
                                "closure_fraction": float(a),
                                "point_part_m": (inv[:3, :3] @ p + inv[:3, 3]).tolist(),
                                "normal_part": (inv[:3, :3] @ dvec).tolist(),
                            }
                            for i, (a, p, dvec) in hits.items()
                        ],
                    }
                )
    bank.sort(key=lambda c: -c["quality"])
    return bank, rejects


def gravity_carry(c):
    """Fraction of contact normals (part frame) with an upward gravity-carrying component."""
    ns = [np.array(x["normal_part"]) for x in c["contacts"]]
    if not ns:
        return 0.0
    return float(np.mean([n[2] > 0.3 for n in ns]))


def com_offsets(c):
    return [float(np.linalg.norm(np.array(x["point_part_m"])[[0]])) for x in c["contacts"]]


def settle_probe(root, pid, slot, d, profile="parts", package=None):
    """Static probe: teleport to depth d, settle, no hand. Reports tilt and stays-on-shelf."""
    F = pulled_fixture(root, pid, slot, d, profile, package)
    teleport = F.initial.copy()  # the teleported pose, before any settling in the constructor
    # Static probe with the hand parked far away (no hand contact), as in pullout.py.
    far = np.array([-0.32, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0])  # park above the part; a -x park sweeps through the protruding front end
    F.d.qpos[:7] = far
    F.d.qpos[F.qi] = F.qready
    mj.mj_forward(F.m, F.d)
    for _ in range(2000):
        F.step(far, F.qready)
    F.initial = teleport
    return {
        "d_m": round(d, 4),
        "com_x_m": round(float(F.com_world()[0]), 4),
        "tilt_deg": round(F.tilt_deg(), 3),
        "settled_shift_mm": round(float(np.linalg.norm(F.part_T()[:3, 3] - F.initial[:3, 3]) * 1000), 3),
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("pid")
    p.add_argument("slot")
    p.add_argument("--d1", type=float)
    p.add_argument("--probe", action="store_true")
    a = p.parse_args()
    t = time.time()
    if a.probe:
        for d in np.arange(0.10, 0.42, 0.02):
            print(settle_probe(a.root, a.pid, a.slot, float(d)))
    print("elapsed", round(time.time() - t, 1))


# Matrix runner ----------------------------------------------------------------

PARTS = {"part1": "part1", "part2": "part2", "part3": "part3"}


def _pull_candidate(lib_dir, pid):
    lib = json.loads((Path(lib_dir) / f"{pid}.json").read_text())
    return next(c for c in lib["candidates"] if c.get("bench_short"))


def _clear_m(root, pid):
    s = json.loads((Path(root) / "parts" / pid / "properties.json").read_text())
    return float(s["size_m"][0]) + 0.05


def bank_job(job):
    """job = {root, pid, slot, kind, d1, out}. Writes the candidate bank once, reused by trials."""
    t = time.time()
    F = pulled_fixture(job["root"], job["pid"], job["slot"], job["d1"])
    bank, rejects = build_bank(F, job["kind"])
    Path(job["out"]).write_text(json.dumps({"job": job, "candidates": bank, "rejects": rejects,
                                            "elapsed_s": round(time.time() - t, 1)}, indent=1))
    return {"job": job, "n": len(bank), "rejects": rejects, "elapsed_s": round(time.time() - t, 1)}


def attempt_job(spec):
    """Runs one trial. Each call is recorded even on error."""
    t = time.time()
    rec = {k: spec[k] for k in ("id", "pid", "slot", "dest", "strategy", "profile", "solver", "seed", "d1")}
    try:
        root = spec["root"]
        pull = _pull_candidate(spec["lib"], spec["pid"])
        if spec["strategy"] == "control-end":
            # Control: the library end pinch (the same grasp as the pull) reused as the regrasp.
            bank = [pull]
            reg = pull
            direct = False
        elif spec["strategy"].startswith("direct"):
            bank = json.loads(Path(spec["bank"]).read_text())["candidates"]
            reg = bank[0] if bank else None
            direct = True
        else:
            bank = json.loads(Path(spec["bank"]).read_text())["candidates"]
            reg = bank[0] if bank else None
            direct = False
        rec["bank_size"] = len(bank)
        if reg is None:
            rec.update(stop_at="no-candidate", flags_by_stage=[], stages={})
            rec["elapsed_s"] = round(time.time() - t, 1)
            return rec
        rec["reg_candidate"] = reg["id"]
        rec["reg_quality"] = reg["quality"]
        impr = STICK_IMPRATIO if spec["solver"] == "stick" else RELEASE_IMPRATIO
        F = Fixture(root, spec["pid"], spec["slot"], spec["dest"], spec["profile"], impratio=impr)
        pull_used = reg if direct else pull
        fp = spec.get("first_pose", "observed")
        rec["first_pose"] = fp
        out = run_trial(F, pull_used, reg, pull_used, spec["d1"], spec["seed"], _clear_m(root, spec["pid"]), direct=direct, first_pose=fp)
        rec.update(out)
    except Exception as exc:  # recorded, never dropped
        rec["error"] = f"{type(exc).__name__}: {exc}"
    rec["elapsed_s"] = round(time.time() - t, 1)
    return json.loads(json.dumps(rec, default=_jsonable))


def _jsonable(o):
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(type(o).__name__)


def run_plan(plan_path, out_dir, workers=8):
    from concurrent.futures import ProcessPoolExecutor

    plan = json.loads(Path(plan_path).read_text())
    out = Path(out_dir)
    (out / "banks").mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(workers) as ex:
        banks = list(ex.map(bank_job, plan["bank_jobs_list"]))
        (out / "bank_log.json").write_text(json.dumps(banks, indent=1))
        results = out / "results.jsonl"
        with results.open("a") as f:
            for rec in ex.map(attempt_job, plan["attempts"]):
                f.write(json.dumps(rec) + "\n")
                f.flush()
    return len(plan["attempts"])


def control_reclose(F, pull, seed=0, hold_steps=220):
    """Positive control (c): grasp with the library pinch, open (release), re-close at the identical
    pose with no motion and no noise. Returns the opposition over the settled final window."""
    tr = Trace(F)
    part0 = F.part_T()
    h = _wxyz_pose(part0 @ np.asarray(pull["T_part_hand"]))
    pre = h.copy()
    pre[0] -= pull.get("approach_m", 0.08)
    qo, qc = _qarr(pull, "open"), _qarr(pull, "close")
    F.d.qpos[:7] = pre
    F.d.qpos[F.qi] = qo
    mj.mj_forward(F.m, F.d)
    tr.begin("approach")
    _segment(F, tr, 1150, pre, h, qo, qo)
    tr.begin("grasp")
    _segment(F, tr, 520, h, h, qo, qc, grip=True)
    _segment(F, tr, hold_steps, h, h, qc, qc, grip=True)
    tr.begin("release")
    _segment(F, tr, 400, h, h, qc, qo)
    tr.begin("reclose")
    _segment(F, tr, 520, h, h, qo, qc, grip=True)
    tr.opp_n = tr.grip_n = 0
    _segment(F, tr, hold_steps, h, h, qc, qc, grip=True)
    return {"opposition_final_window": round(tr.opposition(), 4), "flags": sorted(tr.bad),
            "history": [[s_, f_] for s_, f_ in tr.history if f_]}


def _pitch_about(h, pivot, theta):
    """Hand pose h (wxyz) rotated by theta about world Y through the pivot point (pinch centroid)."""
    R_h = Rot.from_quat(np.roll(h[3:], -1)).as_matrix()
    R_y = Rot.from_rotvec([0.0, theta, 0.0]).as_matrix()
    pos = pivot + R_y @ (h[:3] - pivot)
    q = Rot.from_matrix(R_y @ R_h).as_quat()
    return np.r_[pos, np.roll(q, 1)]


def run_hang(F, pull, d_pitch, theta_deg, sign, extra_m=0.10, seed=0, first_pose="cad", hold_steps=2000):
    """Pull with the end pinch to d_pitch, then pitch the wrist about Y while withdrawing.

    sign=+1 or -1 chooses the pitch direction. Returns per-stage flags and the hang metrics.
    Floor clearance is measured from the part vertices in world coordinates (floor at z=0).
    """
    tr = Trace(F)
    part0 = F.part_T()
    est0 = F.initial if first_pose == "cad" else part0
    h = _wxyz_pose(est0 @ np.asarray(pull["T_part_hand"]))
    pre = h.copy()
    pre[0] -= pull.get("approach_m", 0.08)
    qo, qc = _qarr(pull, "open"), _qarr(pull, "close")
    F.d.qpos[:7] = pre
    F.d.qpos[F.qi] = qo
    mj.mj_forward(F.m, F.d)
    tr.begin("approach")
    _segment(F, tr, 1150, pre, h, qo, qo)
    tr.begin("grasp")
    tr.opp_n = tr.grip_n = 0
    _segment(F, tr, 520, h, h, qo, qc, grip=True)
    _segment(F, tr, 220, h, h, qc, qc, grip=True)
    tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()
    tr.cum_ref = np.linalg.inv(F.part_T()) @ F.hand_T()  # closure reference for the whole hang
    tr.begin("pull")
    end = _shift(h, -d_pitch)
    _segment(F, tr, int(1000 * d_pitch / 0.15) + 300, h, end, qc, qc, grip=True)
    # Pinch centroid (part frame, mean of candidate contact points) mapped to world.
    pc = np.mean([np.asarray(x["point_part_m"]) for x in pull["contacts"]], axis=0)
    pivot = F.part_T() @ np.r_[pc, 1.0]
    pivot = pivot[:3]
    tr.begin("pitch")
    tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()
    tr.drift_t = tr.drift_r = 0.0
    n = int(1000 * (extra_m + abs(theta_deg) * np.pi / 180 * 1.0) / 0.12) + 1500
    v = np.linspace(0, 1, n)
    v = v * v * (3.0 - 2.0 * v)
    theta = sign * np.radians(theta_deg)
    for k in range(n):
        sk = v[k]
        p = _pitch_about(end, pivot, theta * sk)
        p[0] -= extra_m * sk
        p[3:] /= np.linalg.norm(p[3:])
        F.step(p, qc)
        tr.check(grip=True)
    pitch_max_mm = round(tr.drift_t * 1000, 3)
    pitch_max_deg = round(float(np.degrees(tr.drift_r)), 3)
    tr.begin("hang-hold")
    tr.ref = np.linalg.inv(F.part_T()) @ F.hand_T()
    tr.drift_t = tr.drift_r = 0.0
    p_end = p.copy()
    _segment(F, tr, hold_steps, p_end, p_end, qc, qc, grip=True)
    tr.flush()
    # Geometry in world coordinates: floor z = 0, part vertices from the settled pose.
    Tp = F.part_T()
    world = (F.verts @ Tp[:3, :3].T + Tp[:3, 3])
    world[:, 2] += F.C_src[2]  # bench z -> world z
    z_min = float(world[:, 2].min())
    com_world = F.com_world() + np.array([0, 0, F.C_src[2]])
    hand_z = float(F.hand_T()[2, 3] + F.C_src[2])
    return {
        "flags_by_stage": [[s_, f_] for s_, f_ in tr.history if f_],
        "opposition": round(tr.opposition(), 4),
        "drift_closure_mm": round(tr.drift_t * 1000, 3),
        "drift_closure_deg": round(float(np.degrees(tr.drift_r)), 3),
        "floor_clearance_mm": round(z_min * 1000, 2),
        "com_height_m": round(float(com_world[2]), 4),
        "com_x_m": round(float(F.com_world()[0]), 4),
        "hand_height_m": round(hand_z, 4),
        "com_below_pinch_mm": round(float((pivot[2] - (com_world[2] - F.C_src[2])) * 1000), 2),
        "pivot_world_m": [round(float(x), 4) for x in pivot + np.array([0, 0, F.C_src[2]])],
        "drift_since_closure_mm": round(tr.cum_t * 1000, 3),
        "drift_since_closure_deg": round(float(np.degrees(tr.cum_r)), 3),
        "tilt_from_vertical_deg": round(float(np.degrees(np.arccos(np.clip(abs((Tp[:3, :3] @ F.R.T @ np.array([1.0, 0, 0]))[2]), 0, 1)))), 2),
        "pitch_max_drift_mm": pitch_max_mm,
        "pitch_max_drift_deg": pitch_max_deg,
        "lost_stage": tr.lost_stage,
        "stop_flags": sorted(tr.bad),
    }
