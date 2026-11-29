"""Compare original geometry, actual colored landmarks, and sensor replay for one pair."""
import json
from pathlib import Path
import re
import sys
from xml.etree import ElementTree as ET

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent / "nov29-head-rgb-min-tags"))
from audit import measure


def inventory(folder):
    geoms = [g.get("name", "") for g in ET.parse(folder / "scene.xml").iter("geom")]
    features = {}
    for label, pattern in {"posts": "datum_post[0-9]+", "raised_balls": "inspection_[0-9]+",
                           "small_face_dots": "boss_dot[0-9]+", "face_paint": "mark-?[0-9]+"}.items():
        features[label] = sum(bool(re.fullmatch("part_[0-9]+_" + pattern, g)) for g in geoms)
    return features


def compare(base, candidate):
    original, reduced = (measure(p) for p in (base, candidate))
    for field in ("physical", "ids", "initial_state_hash", "initial_pose", "part_initial_pose", "seed"):
        assert original[field] == reduced[field], field
    assert original["ids"] == [106,107,110,197,198,199,302,307,309,312,337,339,344]
    with_posts, without = inventory(base), inventory(candidate)
    assert with_posts == dict(posts=45, raised_balls=45, small_face_dots=60, face_paint=30)
    assert without == {**with_posts, "posts": 0, "raised_balls": 0}
    data = {"control": original, "candidate": reduced, "fixtures": [with_posts, without]}
    (study / f"{original['seed']}.json").write_text(json.dumps(data, indent=2) + "\n")


if __name__ == "__main__":
    compare(*map(Path, sys.argv[1:]))
