"""Run a compact order using only actual mounted RGB-D images for manipulation."""

import argparse
import xml.etree.ElementTree as ET
from functools import partial
from pathlib import Path

import numpy as np

from ..physics.scene import GRASP_SITE, nums
from .batch_physics import run
from .compact_cell import cell
from .compact_trials import GuidedPocketTrial
from .guarded_release import GuardedReleaseTrial
from .mounted_rgbd import MountedRGBD
from .physics import rz


class MountedCameraTrial(GuidedPocketTrial):
    use_rack_depth = False
    lift_optical_method = "mounted RGB-D images"

    def __init__(
        self,
        *args,
        top_mount=True,
        housing=False,
        forward_mount=False,
        hide_housing=False,
        **kwargs,
    ):
        self.top_mount = top_mount
        self.forward_mount = forward_mount
        self.housing = housing
        self.hide_housing = hide_housing
        super().__init__(*args, **kwargs)
        self.lens = MountedRGBD(self.model)
        self.cache = {}
        self.image_fixes = {}
        self.hand_to_part = None

    def _make_scene(self, *args):
        xml = super()._make_scene(*args)
        if not self.top_mount:
            return xml
        root = ET.fromstring(xml)
        body = root.find(".//body[@name='right_wrist_yaw_link']")
        cam = body.find("camera[@name='grasp_face_depth']")
        offset = np.array(
            [-0.060, 0.015, 0.095] if self.forward_mount else [-0.110, -0.040, 0.065]
        )
        location = np.array(GRASP_SITE) + offset
        forward = np.array([-0.020, 0.0, 0.0]) - offset
        forward /= np.linalg.norm(forward)
        side = np.cross(forward, [0.0, 0.0, 1.0])
        side /= np.linalg.norm(side)
        cam.set("pos", nums(location))
        cam.set("xyaxes", nums([*side, *np.cross(side, forward)]))
        if self.housing:
            # A 12 g prototype camera plus a short 3 g bracket. The pinhole sits
            # in front of the casing, with collision masks inherited from the wrist.
            faces = next(
                g for g in body.findall("geom") if int(g.get("contype", "0")) > 0
            )
            props = {k: faces.get(k) for k in ("contype", "conaffinity")}
            ET.SubElement(
                body,
                "geom",
                name="right_wrist_depth_camera_case",
                type="box",
                pos=nums(location - 0.012 * forward),
                xyaxes=cam.get("xyaxes"),
                size=".016 .010 .009",
                mass=".012",
                group="4" if self.hide_housing else "1",
                rgba=".18 .2 .21 1",
                **props,
            )
            ET.SubElement(
                body,
                "geom",
                name="right_wrist_depth_camera_bracket",
                type="capsule",
                fromto=nums([0.022, 0.014, 0.024, *(location - 0.012 * forward)]),
                size=".0035",
                mass=".003",
                group="4" if self.hide_housing else "1",
                rgba=".35 .37 .38 1",
                **props,
            )
        return ET.tostring(root, encoding="unicode")

    def _fail(self, reason):
        if reason in ("orientation_unobserved", "load_observation_missing"):
            if getattr(self, "unseen_phase", None) != self.phase:
                self.unseen_phase = self.phase
                self.unseen_until = self.data.time + 0.70
            if self.data.time < self.unseen_until:
                self._leg(np.zeros(3))
                return
        super()._fail(reason)

    def _select(self):
        super()._select()
        self.cache = {}
        self.hand_to_part = None

    def _read(self, name, around, prior):
        key = (name, self.data.time, tuple(np.round(around, 4)))
        if key not in self.cache:
            if len(self.cache) > 16:
                self.cache.clear()
            pose = self.lens.read(self.data, name, around, self.part_type, prior)
            self.cache[key] = (
                pose,
                self.lens.last_marker_pixels if pose is not None else 0,
            )
            if pose is not None:
                self.image_fixes[name] = self.image_fixes.get(name, 0) + 1
        pose, self.recent_pixels = self.cache[key]
        return pose

    def _observe_source(self):
        estimate = cell("source", self.orders[self.order_index]["source"]) + [
            0.0,
            0.0,
            0.045,
        ]
        around = self._in_native(estimate)
        prior = rz(-self.map_yaw)
        for name in ("g1_head_rgb", "grasp_face_depth"):
            pose = self._read(name, around, prior)
            if pose is None:
                continue
            position, rotation = pose
            local_rotation = rz(self.map_yaw) @ rotation
            if self.closure > 0.6:
                self.hand_to_part = (
                    self.data.site_xmat[self.tool_id].reshape(3, 3).T @ rotation
                )
            return {
                "xyz": self._in_map(position).tolist(),
                "yaw": float(np.arctan2(local_rotation[1, 0], local_rotation[0, 0])),
                "pixels": self.recent_pixels,
                "sensor": name,
            }
        return None

    def _holding_view(self, name):
        tcp = self.data.site("grasp_center")
        wrist = tcp.xmat.reshape(3, 3)
        if self.hand_to_part is None:
            self.hand_to_part = self.rot.T.copy()
        prior = wrist @ self.hand_to_part
        pose = self._read(name, tcp.xpos, prior)
        if pose is not None and self.closure > 0.7:
            self.hand_to_part = wrist.T @ pose[1]
        return pose

    def _inspect_held(self):
        for name in ("grasp_face_depth", "g1_head_rgb"):
            pose = self._holding_view(name)
            if pose is not None:
                return pose
        return None

    def _face_pose(self):
        if self.phase in ("reach", "close"):
            tcp = self.data.site("grasp_center")
            return self._read("grasp_face_depth", tcp.xpos, rz(-self.map_yaw))
        return self._inspect_held()

    def summary(self):
        report = super().summary()
        report["manipulation_sensing"] = "rendered head and wrist RGB + depth"
        report["image_pose_fixes"] = self.image_fixes
        report["wrist_depth_mount"] = (
            "upper forward"
            if self.forward_mount
            else "upper"
            if self.top_mount
            else "lower"
        )
        report["wrist_camera_colliding_housing"] = self.housing
        report["wrist_camera_housing_visible"] = self.housing and not self.hide_housing
        return report

    def close(self):
        self.lens.close()


class GuardedMountedTrial(MountedCameraTrial, GuardedReleaseTrial):
    def _face_observation(self):
        return self._face_pose()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=3)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--lower-mount", action="store_true")
    parser.add_argument("--forward-mount", action="store_true")
    parser.add_argument("--guard-release", action="store_true")
    parser.add_argument("--nose-pocket", action="store_true")
    parser.add_argument("--source", type=int, choices=range(1, 16))
    parser.add_argument("--target", type=int, choices=range(1, 16))
    parser.add_argument("--housing", action="store_true")
    parser.add_argument(
        "--hide-housing",
        action="store_true",
        help="Reproduce the early camera housing visibility ablation.",
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    factory = partial(
        GuardedMountedTrial if args.guard_release else MountedCameraTrial,
        forward_mount=args.forward_mount,
        fixture_set="pilot",
        seat_feedback=True,
        grasp_feedback=True,
        retry_free_turn=True,
        top_mount=not args.lower_mount,
        housing=args.housing,
        hide_housing=args.hide_housing,
        nose_pocket=args.nose_pocket,
    )
    if (args.source is None) != (args.target is None):
        parser.error("Supply both source and target cells.")
    orders = None if args.source is None else [(args.source - 1, args.target - 1)]
    run(
        args.out,
        seed=args.seed,
        count=args.count if orders is None else 1,
        orders=orders,
        units_per_family=5,
        arm_body_contact=True,
        job_factory=factory,
    )
