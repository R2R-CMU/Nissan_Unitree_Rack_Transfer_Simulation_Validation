"""Compare mechanical state and decode the actual head-camera archive independently of the controller."""
import collections
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from sim_kitting.fullstack.onboard_labels import retained_serial_faces
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners

previous = Path(__file__).resolve().parent.parent / "nov29-tag-layout/verify_layout.py"
spec = importlib.util.spec_from_file_location("layout", previous)
layout = importlib.util.module_from_spec(spec)
spec.loader.exec_module(layout)
control, candidate, output = map(Path, sys.argv[1:])
cv2.setNumThreads(1)
get = lambda path: json.loads(path.read_text())
a, b = [get(path / "onboard-score.json") for path in (control, candidate)]
assert a["seed"] == b["seed"] and a["initial_pose"] == b["initial_pose"]
assert (a["by_order"][0]["source"], a["by_order"][0]["destination"]) == (b["by_order"][0]["source"], b["by_order"][0]["destination"])
physical = layout.physics_signature(control / "scene.xml")
assert layout.physics_signature(candidate / "scene.xml") == physical
baseline, reduced = [layout.count(path / "scene.xml") for path in (control, candidate)]
assert len(baseline) == 94 and len(reduced) == 49 and {i for i in baseline if i<400} == reduced
assert set(surveyed_tag_corners()) == reduced
assert not any(list(retained_serial_faces(f)) for f in ("back_door_finisher","lh_upper_b_pillar","upper_hatch_finisher"))

def measure(path, score, printed):
    captures = path / "sensors"
    exposures = get(captures / "exposures.json")
    reader = layout.PrintedPartReader().detector
    ids = collections.Counter()
    frames_with_serial = 0
    for shot in exposures:
        assert shot["camera"] == "head" and "depth" in shot
        image = cv2.imread(str(captures / shot["rgb"]))
        assert hashlib.sha256(cv2.cvtColor(image,cv2.COLOR_BGR2RGB).tobytes()).hexdigest() == shot["rgb_sha256"]
        _, found, _ = reader.detectMarkers(image)
        seen = set(map(int, found.flatten())) if found is not None else set()
        frames_with_serial += bool(printed.intersection(seen) & set(range(400,475)))
        ids.update(seen)
    replay = get(path / "sensor-replay.json")
    assert score["provenance"]["audit_passed"] and replay["passed"] and replay["max_command_delta"] == 0
    v = score["provenance"]["vision"]
    return dict(run=path.name, source=score["by_order"][0]["source"], dest=score["by_order"][0]["destination"],
                family=score["by_order"][0]["family"], completed=score["completed_without_help"], drops=score["drops"],
                help=score["operator_interventions"], seconds=score["sim_seconds"], stop=score["stop"],
                accepted=score["by_order"][0], fixes=v["part_fixes"], head_fixes=v["head_tag_fixes"],
                head_frames=len(exposures), printed_seen_frames=frames_with_serial,
                decoded_id_counts=dict(sorted(ids.items())), replay_ticks=replay["ticks"],
                printed_ids=sorted(printed), hardware=score["hardware"], training_episodes=score["training_episodes"])
first, second = measure(control,a,baseline), measure(candidate,b,reduced)
assert not any(400 <= i <= 474 for i in second["decoded_id_counts"])
assert not any(n for k,n in second["fixes"].items() if "printed serial" in k)
output.write_text(json.dumps(dict(seed=a["seed"], initial_pose_sha256=hashlib.sha256(json.dumps(a["initial_pose"],sort_keys=True).encode()).hexdigest(),
                                  physical=physical,control=first,candidate=second),indent=2)+"\n")
print("Checked",candidate.name,second["stop"],second["fixes"],flush=True)
