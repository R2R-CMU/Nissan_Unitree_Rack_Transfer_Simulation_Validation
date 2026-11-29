"""Execute two paired work orders on the frozen stock layouts and retain full recordings."""
import json
from pathlib import Path
import sys

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parent / "nov29-no-part-tags"))
import trial

protocol = json.loads((study / "protocol.json").read_text())
trial.lease = trial.lease.with_name("0")
trees = {94: trial.original, 49: trial.candidate}
recordings = []
for seed, layouts in zip(protocol["seeds"], protocol["order_of_layouts"]):
    for count in layouts:
        name = protocol["layouts"][str(count)]
        tree = trees[count]
        folder = trial.runs / f"{name}-{seed}-head-rgbd-shipment"
        if not (folder / "onboard-score.json").exists():
            if folder.exists() and any(folder.iterdir()):
                raise RuntimeError(f"An unfinished run is preserved at {folder}")
            trial.reserved(tree, "-m", "sim_kitting.fullstack.onboard_trials", folder,
                           "--cohort", name, "--profile", "head-rgbd", "--seed", seed)
        if not (folder / "sensor-replay.json").exists():
            trial.run(tree, "-m", "sim_kitting.fullstack.onboard_replay", folder)
        recordings.append(folder)

for folder in recordings:
    receipt = study / (folder.name + "-views.json")
    if not receipt.is_file():
        trial.reserved(trial.live, study.parent / "nov29-all-cell-tag-comparison/view.py",
                       folder, receipt)
trial.run(trial.candidate, study / "report.py")
