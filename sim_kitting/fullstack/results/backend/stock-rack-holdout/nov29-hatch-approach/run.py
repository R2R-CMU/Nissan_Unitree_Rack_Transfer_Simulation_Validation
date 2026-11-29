"""Test a lower open-hand approach on the original tagged racks without changing the station."""
import json
from pathlib import Path
import shutil
import sys
import tempfile

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent / "nov29-no-part-tags"))
import trial

plan = json.loads((study / "protocol.json").read_text())
name = plan["candidate"]
tree = trial.deployments / ("onboard-frozen-" + name)
trial.lease = trial.lease.with_name("2")
if not tree.exists():
    with tempfile.TemporaryDirectory(dir=trial.deployments) as scratch:
        staged = Path(scratch) / "tree"
        shutil.copytree(trial.original, staged, symlinks=True, ignore=shutil.ignore_patterns("__pycache__"))
        folder = staged / "sim_kitting/fullstack"
        module = folder / "physics.py"
        src = module.read_text()
        before = "        if phase=='walk_to_source':\n            hand=self._carried_pose()"
        after = """        approach_height = .048
        if self.part_type == 'upper_hatch_finisher' and self.source_slot >= 5:
            approach_height = .015
""" + before
        assert src.count(before) == 1
        src = src.replace(before, after)
        for x in ("-.215", "-.215+travel"):
            old = f"self.pick+[{x},0,.048]"
            assert src.count(old) == 1
            src = src.replace(old, f"self.pick+[{x},0,approach_height]")
        module.write_text(src)
        (folder / "results/onboard-audit.json").unlink()
        staged.rename(tree)
audit = tree / "sim_kitting/fullstack/results/onboard-audit.json"
if not audit.exists():
    trial.reserved(tree, "-m", "sim_kitting.fullstack.onboard_qualification")
revision = ("from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; "
            "from sim_kitting.fullstack.onboard_campaign import frozen_revision; import json; "
            "a=json.loads((HERE/'results/onboard-audit.json').read_text()); "
            "assert a['passed'] and a['source_hashes']==fingerprints(); "
            f"frozen_revision(HERE/'results/onboard', {name!r})")
trial.run(tree, "-c", revision)
cases = []
for seed in plan["seeds"]:
    folder = trial.runs / f"{name}-{seed}-head-rgbd-shipment"
    if not (folder / "onboard-score.json").is_file():
        if folder.exists() and any(folder.iterdir()):
            raise RuntimeError(f"Unfinished original retained at {folder}")
        trial.reserved(tree, "-m", "sim_kitting.fullstack.onboard_trials", folder, "--profile", "head-rgbd",
                       "--cohort", name, "--seed", seed)
    if not (folder / "sensor-replay.json").is_file():
        trial.run(tree, "-m", "sim_kitting.fullstack.onboard_replay", folder)
    cases.append(folder)
    trial.run(tree, study.parent / "nov29-persistent-orders/contacts.py", folder, study / (folder.name+"-contacts.json"))

for folder in cases:
    receipt = study / (folder.name + "-views.json")
    if not receipt.is_file():
        trial.reserved(trial.live, study.parent / "nov29-all-cell-tag-comparison/view.py", folder, receipt)
