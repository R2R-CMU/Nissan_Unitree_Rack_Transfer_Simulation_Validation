"""Reread actual head frames in the last three seconds; preserve raw and detected IDs."""
import cv2
import json
from pathlib import Path
import sys
from trial import run_folder, spec, study


def read(path):
    return json.loads(path.read_text())


def observe(folder):
    head = folder / "sensors"
    score = read(folder / "onboard-score.json")
    end = score["sim_seconds"]
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    rows = []
    for ex in read(head / "exposures.json"):
        if ex["t"] < end - 3:
            continue
        frame = cv2.imread(str(head / ex["rgb"]), cv2.IMREAD_GRAYSCALE)
        assert frame is not None
        _, numbers, _ = detector.detectMarkers(frame)
        rows.append(dict(t=ex["t"], frame=ex["rgb"], sha256=ex["rgb_sha256"],
                         detected=[] if numbers is None else sorted(int(v) for v in numbers.flatten())))
    assert rows
    last = [r["t"] for r in rows if r["detected"]]
    return dict(end_s=end, status=score["stop"], total=len(rows), with_sign=sum(bool(r["detected"]) for r in rows),
                last_visible_s_in_window=last[-1] if last else None, rows=rows,
                recent_policy_transitions=score["provenance"]["vision"]["events"][-5:])


if __name__ == "__main__":
    outcomes={}
    for seed in spec["seeds"]:
        for key in ("control","candidate"):
            folder=run_folder(spec[key],seed)
            outcomes[folder.name]=observe(folder)
    (study/"terminal-optics.json").write_text(json.dumps(outcomes,indent=2)+"\n")
