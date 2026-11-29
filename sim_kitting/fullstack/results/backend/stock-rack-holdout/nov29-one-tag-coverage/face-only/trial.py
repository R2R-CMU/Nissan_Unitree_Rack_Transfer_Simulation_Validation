"""Run the 8-sign face-only study on the original rack, yielding between trials."""
import importlib.util
import json
from pathlib import Path
import shutil
import tempfile
import time

study = Path(__file__).resolve().parent
holdout = study.parent.parent
spec = json.loads((study / "protocol.json").read_text())
worker_spec = importlib.util.spec_from_file_location("lease", holdout / "nov29-no-part-tags/trial.py")
worker = importlib.util.module_from_spec(worker_spec)
worker_spec.loader.exec_module(worker)
worker.lease = worker.lease.with_name("1")
control = worker.deployments / ("onboard-frozen-" + spec["control"])
candidate = worker.deployments / ("onboard-frozen-" + spec["candidate"])


def run_folder(cohort, seed):
    return worker.runs / f"{cohort}-{seed}-head-rgb-s08"


def freeze():
    selection = json.loads((study.parent / "reduced-layout.json").read_text())
    assert selection["kept_ids"] == spec["fixed_marker_ids"]
    base_line = "ROUTE_TAG_IDS = frozenset(" + repr(tuple(selection["installed_ids"])) + ")"
    change = "ROUTE_TAG_IDS = frozenset(" + repr(tuple(spec["fixed_marker_ids"])) + ")"
    module = Path("sim_kitting/fullstack/onboard_vision.py")
    original = (control / module).read_text()
    assert original.count(base_line) == 1
    exact = original.replace(base_line, change)
    if not candidate.exists():
        with tempfile.TemporaryDirectory(dir=worker.deployments) as directory:
            path = Path(directory) / "tree"
            shutil.copytree(control, path, symlinks=True, ignore=shutil.ignore_patterns("__pycache__"))
            (path / module).write_text(exact)
            (path / module.parent / "results/onboard-audit.json").unlink()
            path.rename(candidate)
    assert (candidate / module).read_text() == exact


def main():
    freeze()
    if not (candidate / "sim_kitting/fullstack/results/onboard-audit.json").is_file():
        worker.reserved(candidate, "-m", "sim_kitting.fullstack.onboard_qualification")
    worker.run(candidate, "-c",
        "import json; from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
        "from sim_kitting.fullstack.onboard_trials import HERE, fingerprints; "
        "from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; "
        "a=json.loads((HERE/'results/onboard-audit.json').read_text()); "
        "assert a['passed'] and a['source_hashes']==fingerprints(); "
        f"assert sorted(surveyed_tag_corners())=={spec['fixed_marker_ids']!r}; "
        f"frozen_revision(HERE/'results/onboard',{spec['candidate']!r})")
    for seed in spec["seeds"]:
        folder = run_folder(spec["candidate"], seed)
        if not (folder / "onboard-score.json").is_file():
            if folder.exists() and any(folder.iterdir()):
                raise RuntimeError(f"Incomplete trial retained at {folder}")
            worker.reserved(candidate, "-m", "sim_kitting.fullstack.onboard_trials", folder,
                            "--source", spec["source"], "--seed", seed,
                            "--profile", spec["profile"], "--cohort", spec["candidate"])
        if not (folder / "sensor-replay.json").is_file():
            worker.run(candidate, "-m", "sim_kitting.fullstack.onboard_replay", folder)
        time.sleep(2)
    for seed in spec["seeds"]:
        folder = run_folder(spec["candidate"], seed)
        base = run_folder(spec["control"], seed)
        while not (base / "sensor-replay.json").is_file():
            time.sleep(4)
        audit = study / (folder.name + "-audit.json")
        if not audit.is_file():
            worker.run(candidate, holdout / "nov29-head-rgb-min-tags/audit.py",
                       base, folder, audit, study.parent / "reduced-layout.json")
        views = study / (folder.name + "-views.json")
        if not views.is_file():
            worker.reserved(worker.live, holdout / "nov29-all-cell-tag-comparison/view.py", folder, views)
        time.sleep(2)


if __name__ == "__main__":
    main()
