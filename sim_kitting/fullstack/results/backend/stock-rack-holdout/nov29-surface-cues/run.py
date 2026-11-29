"""Remove only raised visual landmarks from the optical scene and the part-pose template."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import time

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent / "nov29-head-rgb-min-tags"))
import worker

spec = json.loads((study / "protocol.json").read_text())
control = worker.deploy / ("onboard-frozen-" + spec["control"])
candidate = worker.deploy / ("onboard-frozen-" + spec["candidate"])


def fresh_tree():
    if candidate.exists():
        return
    with tempfile.TemporaryDirectory(dir=worker.deploy) as temporary:
        target = Path(temporary) / "study"
        shutil.copytree(control, target, symlinks=True, ignore=shutil.ignore_patterns("__pycache__"))
        module = target / "sim_kitting/fullstack/onboard_vision.py"
        source = module.read_text()
        replacements = {
            "    scene = ET.tostring(root, encoding='unicode')": """    for part in root.iter('body'):
        for geom in part.findall('geom'):
            name = geom.get('name', '')
            if not (name.startswith('part_') and ('_datum_post' in name or '_inspection_' in name)):
                continue
            assert all(geom.get(key) == '0' for key in ('mass','contype','conaffinity'))
            part.remove(geom)
    scene = ET.tostring(root, encoding='unicode')""",
            "refs = np.vstack((dots(family),[p for _,p in metrology_points(family)]))":
                "refs = np.asarray(dots(family))",
            "for i,hue in enumerate(HUES):": "for i,hue in enumerate(HUES[:len(refs)]):",
            "range(7) if bins[i]": "range(len(refs)) if bins[i]",
        }
        for before, after in replacements.items():
            if source.count(before) != 1:
                raise ValueError("Expected one occurrence of " + before)
            source = source.replace(before, after)
        module.write_text(source)
        (module.parent / "results/onboard-audit.json").unlink()
        target.rename(candidate)


def main():
    fresh_tree()
    if not (candidate / "sim_kitting/fullstack/results/onboard-audit.json").is_file():
        worker.reserved(candidate, "-m", "sim_kitting.fullstack.onboard_qualification")
    worker.run(candidate, "-c",
        "import json; from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
        "from sim_kitting.fullstack.onboard_trials import HERE, fingerprints; "
        "from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; "
        "a=json.loads((HERE/'results/onboard-audit.json').read_text()); "
        "assert a['passed'] and a['source_hashes']==fingerprints() and len(surveyed_tag_corners())==13; "
        f"frozen_revision(HERE/'results/onboard',{spec['candidate']!r})")
    for case in spec["cases"]:
        first = worker.runs / f"{spec['control']}-{case['seed']}-head-rgb-s08"
        folder = worker.runs / f"{spec['candidate']}-{case['seed']}-head-rgb-s08"
        if not (folder / "onboard-score.json").is_file():
            if folder.exists() and any(folder.iterdir()):
                raise RuntimeError(f"Earlier incomplete attempt retained at {folder}")
            worker.reserved(candidate, "-m", "sim_kitting.fullstack.onboard_trials", folder,
                            "--source", 8, "--seed", case["seed"], "--profile", "head-rgb",
                            "--cohort", spec["candidate"])
        if not (folder / "sensor-replay.json").is_file():
            worker.run(candidate, "-m", "sim_kitting.fullstack.onboard_replay", folder)
        worker.run(candidate, study / "compare.py", first, folder)
        time.sleep(2)
    for case in spec["cases"]:
        folder = worker.runs / f"{spec['candidate']}-{case['seed']}-head-rgb-s08"
        receipt = study / (folder.name + "-views.json")
        if not receipt.is_file():
            worker.reserved(worker.live, study.parent / "nov29-all-cell-tag-comparison/view.py", folder, receipt)


if __name__ == "__main__":
    main()
