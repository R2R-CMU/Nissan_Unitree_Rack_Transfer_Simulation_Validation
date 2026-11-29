"""Freeze and exercise the physical nine-sign union on the original G1 station."""
import importlib.util
import json
from pathlib import Path
import shutil
import tempfile
import time

study=Path(__file__).resolve().parent
holdout=study.parent.parent
spec=json.loads((study/"protocol.json").read_text())
loader=importlib.util.spec_from_file_location("station_lease",holdout/"nov29-no-part-tags/trial.py")
worker=importlib.util.module_from_spec(loader)
loader.loader.exec_module(worker)
worker.lease=worker.lease.with_name("1")
base_tree=worker.deployments/("onboard-frozen-"+spec["control"])
candidate=worker.deployments/("onboard-frozen-"+spec["candidate"])


def run_folder(cohort,seed):
    return worker.runs/f"{cohort}-{seed}-head-rgb-s08"


def freeze():
    old=spec["baseline_ids"]
    new=spec["fixed_marker_ids"]
    assert set(new)==set(old)|set(spec["swapped_ids"])
    assert len(set(new))==9 and set(new)-set(old)=={344} and set(new)-set(spec["swapped_ids"])=={198}
    module=Path("sim_kitting/fullstack/onboard_vision.py")
    line=lambda ids: "ROUTE_TAG_IDS = frozenset("+repr(tuple(ids))+")"
    original=(base_tree/module).read_text()
    assert original.count(line(old))==1
    revised=original.replace(line(old),line(new))
    if not candidate.exists():
        with tempfile.TemporaryDirectory(dir=worker.deployments) as tmp:
            tree=Path(tmp)/"tree"
            shutil.copytree(base_tree,tree,symlinks=True,ignore=shutil.ignore_patterns("__pycache__"))
            (tree/module).write_text(revised)
            (tree/module.parent/"results/onboard-audit.json").unlink()
            tree.rename(candidate)
    assert (candidate/module).read_text()==revised
    layout={"installed_ids":spec["reference_ids"],"kept_ids":new,
            "removed_ids":sorted(set(spec["reference_ids"])-set(new))}
    (study/"layout.json").write_text(json.dumps(layout,indent=2)+"\n")


def main():
    freeze()
    if not (candidate/"sim_kitting/fullstack/results/onboard-audit.json").exists():
        worker.reserved(candidate,"-m","sim_kitting.fullstack.onboard_qualification")
    worker.run(candidate,"-c",
        "import json; from sim_kitting.fullstack.onboard_campaign import frozen_revision; "
        "from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; "
        "from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; "
        "a=json.loads((HERE/'results/onboard-audit.json').read_text()); "
        "assert a['passed'] and a['source_hashes']==fingerprints(); "
        f"assert sorted(surveyed_tag_corners())=={spec['fixed_marker_ids']!r}; "
        f"frozen_revision(HERE/'results/onboard',{spec['candidate']!r})")
    for seed in spec["seeds"]:
        f=run_folder(spec["candidate"],seed)
        if not (f/"onboard-score.json").exists():
            if f.exists() and any(f.iterdir()):
                raise RuntimeError(f"Unfinished order preserved at {f}")
            worker.reserved(candidate,"-m","sim_kitting.fullstack.onboard_trials",f,"--source",8,
                            "--seed",seed,"--profile","head-rgb","--cohort",spec["candidate"])
        if not (f/"sensor-replay.json").exists():
            worker.run(candidate,"-m","sim_kitting.fullstack.onboard_replay",f)
        audit=study/(f.name+"-audit.json")
        if not audit.exists():
            worker.run(candidate,holdout/"nov29-head-rgb-min-tags/audit.py",run_folder(spec["reference"],seed),f,audit,study/"layout.json")
        time.sleep(2)
    for seed in spec["seeds"]:
        f=run_folder(spec["candidate"],seed)
        receipt=study/(f.name+"-views.json")
        if not receipt.exists():
            worker.reserved(worker.live,holdout/"nov29-all-cell-tag-comparison/view.py",f,receipt)
        time.sleep(2)


if __name__=="__main__":
    main()
