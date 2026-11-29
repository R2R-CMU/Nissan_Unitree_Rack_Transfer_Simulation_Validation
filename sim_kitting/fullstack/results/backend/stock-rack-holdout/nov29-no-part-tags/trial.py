"""Run the no-part-tags diagnostic against the frozen 94-tag controller on slot 2."""
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

study = Path(__file__).resolve().parent
protocol = json.loads((study / "protocol.json").read_text())
deployments = Path.home() / ".local/share/reel-to-real"
original = deployments / "onboard-frozen-stock-tags94-ba"
candidate = deployments / ("onboard-frozen-" + protocol["candidate"])
live = deployments / "latency-g7xzu7oS"
runs = live / "sim_kitting/fullstack/results/onboard"
lease = Path.home() / ".cache/reel-to-real/onboard-gpu/2"


def freeze():
    if candidate.exists():
        return
    with tempfile.TemporaryDirectory(dir=deployments) as tmp:
        root = Path(tmp) / "tree"
        shutil.copytree(original, root, symlinks=True, ignore=shutil.ignore_patterns("__pycache__"))
        folder = root / "sim_kitting/fullstack"
        labels = folder / "onboard_labels.py"
        code = labels.read_text()
        before = "    # Keep the original printed IDs on the front, top and pickup feature.\n    return ((index,face) for index,face in enumerate(_faces(family)) if index in (0,1,4))"
        after = "    # This fixture has no printed workpiece tags. The color and depth readers remain available.\n    return ()"
        assert code.count(before) == 1
        labels.write_text(code.replace(before, after))
        (folder / "results/onboard-audit.json").unlink(missing_ok=True)
        root.rename(candidate)


def run(tree, *args):
    env = dict(os.environ, PYTHONPATH=str(tree), MUJOCO_GL="egl", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    subprocess.run([str(tree / "venv/bin/python"), "-u", *map(str, args)], cwd=tree, env=env, check=True)


def reserved(tree, *args):
    while True:
        with lease.open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                pass
            else:
                if json.loads((runs / ".station.json").read_text())["status"] not in {"queued", "running", "rendering"}:
                    run(tree, *args)
                    return
        time.sleep(3)


def run_folder(label, order):
    return runs / f"{label}-{order['seed']}-head-rgbd-s{order['source']:02d}"


if __name__ == "__main__":
    freeze()
    audit = candidate / "sim_kitting/fullstack/results/onboard-audit.json"
    if not audit.is_file():
        reserved(candidate, "-m", "sim_kitting.fullstack.onboard_qualification")
    revision = ("from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
                "from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; import json; "
                "a=json.loads((HERE/'results/onboard-audit.json').read_text()); assert a['passed'] and a['source_hashes']==fingerprints(); "
                "frozen_revision(HERE/'results/onboard',"+repr(protocol["candidate"])+")")
    run(candidate, "-c", revision)
    for order in protocol["cases"]:
        case = run_folder(protocol["candidate"], order)
        original_case = run_folder(protocol["control"], order)
        if not (case / "onboard-score.json").is_file():
            if case.exists() and any(case.iterdir()):
                raise RuntimeError("Unfinished run retained at " + str(case))
            reserved(candidate, "-m", "sim_kitting.fullstack.onboard_trials", case, "--profile", protocol["profile"],
                     "--source", order["source"], "--seed", order["seed"], "--cohort", protocol["candidate"])
        if not (case / "sensor-replay.json").exists():
            run(candidate, "-m", "sim_kitting.fullstack.onboard_replay", case)
        run(candidate, study/"evidence.py", original_case, case, study / f"S{order['source']:02d}.json")
    for order in protocol["cases"]:
        folder = run_folder(protocol["candidate"], order)
        reserved(live, study.parent/"nov29-all-cell-tag-comparison/view.py", folder, study / (folder.name+"-views.json"))
