"""Run the ten non-B-pillar jobs; the other five are shared with the B-pillar study."""
import argparse
import fcntl
import json
from pathlib import Path
import sys
import time

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent / "nov29-head-rgb-min-tags"))
import worker

plan = json.loads((study / "protocol.json").read_text())
root = worker.deploy / ("onboard-frozen-" + plan["candidate"])


def folder(arm, case):
    return worker.runs / f"{plan[arm]}-{case['seed']}-head-rgb-s{case['source']:02d}"


def work(lane):
    worker.lease = worker.lease.with_name(str(lane + 1))
    worker.run(root, "-c",
        "import json; from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
        "from sim_kitting.fullstack.onboard_trials import HERE, fingerprints; "
        "from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; "
        "audit=json.loads((HERE/'results/onboard-audit.json').read_text()); "
        "assert audit['passed'] and audit['source_hashes']==fingerprints(); "
        f"assert sorted(surveyed_tag_corners())=={plan['kept_ids']}; "
        f"frozen_revision(HERE/'results/onboard',{plan['candidate']!r})")
    cases = [c for c in plan["cases"] if c["family"] != "lh_upper_b_pillar"][lane::2]
    for c in cases:
        control = folder("control", c)
        target = folder("candidate", c)
        assert (control / "sensor-replay.json").is_file()
        if not (target / "onboard-score.json").is_file():
            if target.exists() and any(target.iterdir()):
                raise RuntimeError(f"Earlier partial run preserved at {target}")
            worker.reserved(root,"-m","sim_kitting.fullstack.onboard_trials",target,
                            "--source",c["source"],"--seed",c["seed"],"--profile","head-rgb",
                            "--cohort",plan["candidate"])
        if not (target / "sensor-replay.json").is_file():
            worker.run(root,"-m","sim_kitting.fullstack.onboard_replay",target)
        time.sleep(2)
    for c in cases:
        target = folder("candidate",c)
        receipt = study / (target.name + "-views.json")
        if not receipt.is_file():
            temp = receipt.with_suffix(".writing")
            worker.reserved(worker.live,study.parent/"nov29-all-cell-tag-comparison/view.py",target,temp)
            temp.replace(receipt)
        time.sleep(2)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("lane",type=int,choices=(0,1))
    lane=cli.parse_args().lane
    with (study/f".lane-{lane}.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        work(lane)
