"""Infer one pick/place recipe per fixed-camera calibration clip from decoded pixels."""

import argparse
from collections import deque
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np

PART_TYPES = {"air_duct", "a_pillar_trim", "sill_trim"}


def digest(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def calibration(path):
    cfg = json.loads(Path(path).read_text())
    for group in ("source", "target"):
        if len(cfg[group]) != 3:
            raise ValueError(f"Define all three {group} rack slots")
        for left, top, right, bottom in cfg[group]:
            if not (0 <= left < right <= 1 and 0 <= top < bottom <= 1):
                raise ValueError(
                    "Slot rectangles must use normalized image coordinates"
                )
    rects = cfg["source"] + cfg["target"]
    for i, (l, t, r, b) in enumerate(rects):
        for a, c, d, e in rects[i + 1 :]:
            if max(a, l) < min(d, r) and max(t, c) < min(e, b):
                raise ValueError("Slot rectangles must have separate interiors")
    if not cfg["markers"] or not set(cfg["markers"]).issubset(PART_TYPES):
        raise ValueError("Use supported part IDs as marker names")
    return cfg


def observe(hsv, bounds, area_range, closing_pixels):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in bounds:
        mask |= cv2.inRange(hsv, np.uint8(lo), np.uint8(hi))
    if closing_pixels > 1:
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE, np.ones((closing_pixels, closing_pixels), np.uint8)
        )
    n, _, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    lo, hi = np.array(area_range) * mask.size
    hits = [i for i in range(1, n) if lo <= stats[i, cv2.CC_STAT_AREA] <= hi]
    if len(hits) != 1:
        return None
    return centroids[hits[0]] / [mask.shape[1], mask.shape[0]]


def locate(point, rects):
    if point is not None:
        x, y = point
        for i, (l, t, r, b) in enumerate(rects):
            if l <= x < r and t <= y < b:
                return i
    return None


def infer_track(points, cfg, fps):
    """Accept stable endpoints and visible travel. Reject a partial or ambiguous clip."""
    dwell = max(3, math.ceil(cfg.get("dwell_seconds", 0.32) * fps))
    if len(points) < 2 * dwell + 2:
        return None
    rects = cfg["source"] + cfg["target"]
    points = list(points)
    # Discard a brief false lock only when the marker returns to its previous
    # neighborhood. A sustained jump or camera cut invalidates the clip.
    last = None
    speed = cfg.get("max_speeds_per_second", 3)
    for j, point in enumerate(points):
        if point is None:
            continue
        if last is not None:
            i, previous = last
            dt = (j - i) / fps
            if np.linalg.norm(point - previous) > 0.04 + speed * dt:
                horizon = min(len(points), j + math.ceil(0.2 * fps) + 1)
                reacquired = any(
                    q is not None and np.linalg.norm(q - previous) < 0.08
                    for q in points[j + 1 : horizon]
                )
                if not reacquired:
                    return None
                points[j] = None
                continue
        last = j, point
    slots = [locate(p, rects) for p in points]

    def anchor(window):
        known = [x for x in window if x is not None]
        if len(known) < math.ceil(0.75 * dwell) or len(set(known)) != 1:
            return None
        return known[0]

    source, dest = anchor(slots[:dwell]), anchor(slots[-dwell:])
    if source is None or dest is None or source >= 3 or dest < 3:
        return None
    visible = [(i, p) for i, p in enumerate(points) if p is not None]
    if len(visible) / len(points) < cfg.get("min_visible_fraction", 0.55):
        return None
    transit = [i for i, p in visible if slots[i] is None]
    if len(transit) < max(2, math.ceil(0.08 * fps)):
        return None
    gap = cfg.get("max_hidden_seconds", 0.8)
    for (i, _), (j, _) in zip(visible, visible[1:]):
        if (j - i - 1) / fps > gap:
            return None
    # A full second destination dwell, then another source dwell, is a second
    # transfer. Keep the one-move file contract explicit.
    arrived = False
    recent = deque(maxlen=dwell)
    for slot in slots:
        recent.append(slot)
        if len(recent) < dwell or slot is None or len(set(recent)) != 1:
            continue
        if slot >= 3:
            if slot != dest:
                return None
            arrived = True
        if arrived and slot < 3:
            return None
    return source, dest - 3, len(visible), len(transit)


def compile_clips(videos, config, source_kind="user_recording"):
    cfg = calibration(config)
    moves, evidence = [], []
    for video in map(Path, videos):
        cap = cv2.VideoCapture(str(video))
        tracks = {name: [] for name in cfg["markers"]}
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not cap.isOpened() or not math.isfinite(fps) or fps <= 0:
            raise ValueError(f"Could not decode {video.name}")
        try:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                width = min(frame.shape[1], 640)
                small = cv2.resize(
                    frame,
                    (width, round(width * frame.shape[0] / frame.shape[1])),
                    interpolation=cv2.INTER_AREA,
                )
                hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
                for name, bounds in cfg["markers"].items():
                    tracks[name].append(
                        observe(
                            hsv,
                            bounds,
                            cfg["area_fraction"],
                            cfg.get("closing_pixels", 1),
                        )
                    )
        finally:
            cap.release()
        hits = [
            (name, r)
            for name, points in tracks.items()
            if (r := infer_track(points, cfg, fps)) is not None
        ]
        if len(hits) != 1:
            raise ValueError(
                f"{video.name}: expected one visible transfer with settled start and end positions, found {len(hits)}"
            )
        name, (source, dest, visible, transit) = hits[0]
        count = len(tracks[name])
        moves.append({"part_type": name, "source_slot": source, "target_slot": dest})
        evidence.append(
            {
                "file": video.name,
                "sha256": digest(video),
                "frames": count,
                "fps": round(fps, 4),
                "duration_s": round(count / fps, 3),
                "visible_frames": visible,
                "frames_between_slots": transit,
            }
        )
    return {
        "schema_version": 1,
        "moves": moves,
        "provenance": {
            "source_kind": source_kind,
            "method": "fixed-camera color marker and calibrated rack zones",
            "calibration_sha256": digest(config),
            "episodes": len(moves),
            "clips": evidence,
        },
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "videos",
        type=Path,
        nargs="+",
        help="One complete transfer per clip, in job order",
    )
    p.add_argument("--calibration", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument(
        "--source-kind",
        choices=["user_recording", "synthetic_fixture", "human_tabletop"],
        default="user_recording",
    )
    args = p.parse_args()
    try:
        job = compile_clips(args.videos, args.calibration, args.source_kind)
    except ValueError as e:
        p.exit(2, f"{e}\n")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(job, indent=2) + "\n")
    print(f"{len(job['moves'])} move(s) written to {args.output}")


if __name__ == "__main__":
    main()
