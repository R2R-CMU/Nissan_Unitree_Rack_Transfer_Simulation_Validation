"""Experimental removable part labels. The policy reads printed IDs from RGB pixels."""

import re
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from ..physics.scene import nums
from .navigation import TAG_DIR, TAG_FAMILY
from .nissan_parts import NISSAN_PARTS


def _faces(family, door_front=False):
    hx, hy, hz = NISSAN_PARTS[family]["half"]
    shell = {
        "lh_upper_b_pillar": ([0.067, 0, -hz + 0.0165], 0.034),
        "upper_hatch_finisher": ([0.068, 0.031, -hz + 0.0155], 0.020),
        "back_door_finisher": ([0.158, 0, -hz + 0.0185], 0.017),
    }[family]
    front = [-hx - 0.0007, 0, 0]
    if door_front and family == "back_door_finisher":
        front = [-hx - 0.0007, 0.008, -0.025]
    return (
        (front, [0, -1, 0], [0, 0, 1], 0.033),
        ([0, 0, hz + 0.0007], [0, -1, 0], [1, 0, 0], 0.022),
        ([0, -hy * 0.55 - 0.0007, 0], [1, 0, 0], [0, 0, 1], 0.023),
        ([0, hy * 0.55 + 0.0007, 0], [-1, 0, 0], [0, 0, 1], 0.023),
        (shell[0], [0, -1, 0], [1, 0, 0], shell[1]),
    )


def _face_corners(face):
    c, r, u, e = face
    r, u = np.asarray(r), np.asarray(u)
    return np.asarray(c) + e * 0.5 * np.stack([-r + u, r + u, r - u, -r - u])


def _mesh(asset, edge):
    name = "stock_label_sheet_" + str(round(edge * 10000))
    if asset.find(f"mesh[@name='{name}']") is None:
        h = edge * 0.625
        verts = [(-h, -h, 0), (h, -h, 0), (h, h, 0), (-h, h, 0), (0, 0, -0.00012)]
        ET.SubElement(
            asset,
            "mesh",
            name=name,
            vertex=nums(np.asarray(verts).ravel()),
            texcoord="0 1 1 1 1 0 0 0 .5 .5",
            face="0 1 2 0 2 3 0 4 1 1 4 2 2 4 3 3 4 0",
        )
    return name


def add_serial_labels(xml, stock, door_front=False):
    root = ET.fromstring(xml)
    asset = root.find("asset")
    for number, family in enumerate(stock):
        body = root.find(f".//body[@name='part_{number + 1:02}']")
        if body is None:
            raise ValueError(f"Missing stock body {number + 1}")
        for face, (center, right, up, edge) in enumerate(_faces(family, door_front)):
            tag = 400 + number * 5 + face
            name = "stock_label_" + str(tag)
            if body.find(f"geom[@name='{name}']") is not None:
                continue
            ET.SubElement(
                asset,
                "texture",
                type="2d",
                name=name,
                file=str(TAG_DIR / f"dock_tag_{tag}.png"),
            )
            ET.SubElement(
                asset,
                "material",
                name=name,
                texture=name,
                emission=".18",
                specular="0",
                texuniform="false",
            )
            ET.SubElement(
                body,
                "geom",
                type="mesh",
                name=name,
                mesh=_mesh(asset, edge),
                pos=nums(center),
                xyaxes=nums([*right, *up]),
                material=name,
                group="3",
                contype="0",
                conaffinity="0",
                mass="0",
            )
    return ET.tostring(root, encoding="unicode")


class PrintedPartReader:
    """One work-order serial and its known label layout are required for a valid match."""

    def __init__(self, door_front=False):
        self.door_front = door_front
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 3
        params.minMarkerPerimeterRate = 0.02
        self.detector = cv2.aruco.ArucoDetector(TAG_FAMILY, params)
        self.previous_frame = None
        self.corners = {}
        self.accepted_tag_ids = ()

    def locate(self, frame, eye, cam_rot, family, unit, around, prior):
        self.accepted_tag_ids = ()
        if not unit or not re.fullmatch(r"part_(0[1-9]|1[0-5])", unit):
            return None
        if self.previous_frame is not frame:
            quad, ids, _ = self.detector.detectMarkers(frame.rgb)
            self.corners = (
                {}
                if ids is None
                else {
                    int(i): q.reshape(4, 2).astype(np.float64)
                    for i, q in zip(ids.flat, quad)
                }
            )
            self.previous_frame = frame
        first = 400 + (int(unit[-2:]) - 1) * 5
        faces = _faces(family, self.door_front)
        matching = {
            i: _face_corners(faces[i - first])
            for i in self.corners
            if first <= i < first + len(faces)
        }
        if not matching:
            return None
        refs = np.concatenate(list(matching.values()))
        pixels = np.concatenate([self.corners[i] for i in matching])
        k = frame.intrinsics()
        world_from_opt = cam_rot @ np.diag([1.0, -1.0, -1.0])
        candidates = []
        for tag, corners in matching.items():
            centre = corners.mean(0)
            ok, rvs, tvs, _ = cv2.solvePnPGeneric(
                corners - centre, self.corners[tag], k, None, flags=cv2.SOLVEPNP_IPPE
            )
            if ok:
                for r, t in zip(rvs, tvs):
                    candidates.append(
                        (r, t - cv2.Rodrigues(r)[0] @ centre.reshape(3, 1))
                    )
        best = None
        for r, t in candidates:
            if not np.isfinite(t).all() or t[2, 0] <= 0.05:
                continue
            r, t = cv2.solvePnPRefineLM(refs, pixels, k, None, r.copy(), t.copy())
            R = cv2.Rodrigues(r)[0]
            xyz = eye + world_from_opt @ t.ravel()
            if np.linalg.norm(xyz - around) > 0.12:
                continue
            opt_pts = refs @ R.T + t.ravel()
            if opt_pts[:, 2].min() < 0.04:
                continue
            proj = cv2.projectPoints(refs, r, t, k, None)[0].reshape(-1, 2)
            uv_err = np.sqrt(np.mean(np.sum((proj - pixels) ** 2, axis=1)))
            if uv_err > 1.7:
                continue
            rot = world_from_opt @ R
            angle = np.arccos(np.clip((np.trace(prior.T @ rot) - 1) * 0.5, -1, 1))
            # Different views of a nearly planar square can have comparable
            # pixel errors. Independent registered depth resolves this ambiguity.
            depth_err = []
            if frame.depth is not None:
                for j, tag in enumerate(matching):
                    quad = pixels[j * 4 : j * 4 + 4]
                    c = quad.mean(0)
                    opt = opt_pts[j * 4 : j * 4 + 4]
                    oc = opt.mean(0)
                    for off, op in zip((quad - c) * 0.55, (opt - oc) * 0.55):
                        x, y = np.rint(c + off).astype(int)
                        patch = frame.depth[
                            max(y - 1, 0) : y + 2, max(x - 1, 0) : x + 2
                        ]
                        usable = patch[np.isfinite(patch)]
                        if len(usable):
                            depth_err.append(abs(np.median(usable) - (oc + op)[2]))
            depth_penalty = np.median(depth_err) if depth_err else 0.0
            if depth_penalty > 0.015 or angle > 1.45:
                continue
            score = (
                uv_err
                + (0.12 * angle if len(matching) == 1 else 0)
                + 85 * depth_penalty
            )
            if best is None or score < best[0]:
                best = score, xyz, rot
        if best is None:
            return None
        self.accepted_tag_ids = tuple(sorted(matching))
        return best[1:]
