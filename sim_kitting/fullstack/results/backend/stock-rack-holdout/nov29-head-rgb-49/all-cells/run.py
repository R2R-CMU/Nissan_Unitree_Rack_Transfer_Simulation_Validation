"""Collect the original 15 rack orders with the head depth channel disabled."""
import argparse
import fcntl
import json
from pathlib import Path
import sys
import time

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent))
import worker


def execute(lane):
    worker.lease = worker.lease.with_name(str(lane))
    with (study / f".lane-{lane}.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run_lane(lane)


def run_lane(lane):
    plan = json.loads((study / "protocol.json").read_text())
    orders = plan["cases"][lane::3]
    worker.run(worker.tree, "-c",
        "from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
        "from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; import json; "
        "a=json.loads((HERE/'results/onboard-audit.json').read_text()); "
        "assert a['passed'] and a['source_hashes']==fingerprints(); "
        "assert not next(p for p in a['profiles'] if p['profile']=='head-rgb')['head_contains_depth']; "
        "frozen_revision(HERE/'results/onboard','stock-noparttag-bb')")
    for order in orders:
        control = worker.folder(order, "head-rgbd")
        case = worker.folder(order, "head-rgb")
        assert (control / "sensor-replay.json").is_file()
        if not (case / "onboard-score.json").is_file():
            if case.exists() and any(case.iterdir()):
                raise RuntimeError(f"An interrupted run is preserved at {case}")
            worker.reserved(worker.tree, "-m", "sim_kitting.fullstack.onboard_trials", case,
                            "--profile", "head-rgb", "--source", order["source"],
                            "--seed", order["seed"], "--cohort", plan["cohort"])
        if not (case / "sensor-replay.json").is_file():
            worker.run(worker.tree, "-m", "sim_kitting.fullstack.onboard_replay", case)
        time.sleep(2)
    for order in orders:
        case = worker.folder(order, "head-rgb")
        name = case.name + "-playback.json"
        if (study.parent / name).exists() or (study / name).exists():
            continue
        temporary = study / (name + ".writing")
        worker.reserved(worker.live, study.parents[1] / "nov29-all-cell-tag-comparison/view.py",
                        case, temporary)
        temporary.replace(study / name)
        time.sleep(2)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("lane", type=int, choices=(0, 1, 2))
    execute(cli.parse_args().lane)
