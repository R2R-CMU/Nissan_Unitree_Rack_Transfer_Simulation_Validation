"""Run the unchanged rack and hardware with only the source-entry check added."""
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
    with tempfile.TemporaryDirectory(dir=trial.deployments) as tmp:
        staged = Path(tmp) / "tree"
        shutil.copytree(trial.original, staged, symlinks=True, ignore=shutil.ignore_patterns("__pycache__"))
        ctl = staged / "sim_kitting/fullstack/onboard_control.py"
        src = ctl.read_text()
        at = "class OnboardPolicy:"
        before = "        # Gravity feedforward from robot-only FK"
        assert src.count(at) == src.count(before) == 1
        src = src.replace(at, (study / "gate.py").read_text() + "\n\n" + at)
        ctl.write_text(src.replace(before, """        no_progress = blocked_entry(self)
        if no_progress is not None:
            self.events.append(no_progress)
            self.cmd = np.zeros(3)
            self._leg(self.cmd)
            self._fail('source_entry_no_progress')
""" + before))
        (staged / "sim_kitting/fullstack/results/onboard-audit.json").unlink()
        staged.rename(tree)
audit = tree / "sim_kitting/fullstack/results/onboard-audit.json"
if not audit.is_file():
    trial.reserved(tree, "-m", "sim_kitting.fullstack.onboard_qualification")
check = ("from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; "
         "from sim_kitting.fullstack.onboard_campaign import frozen_revision; import json; "
         "a=json.loads((HERE/'results/onboard-audit.json').read_text()); "
         "assert a['passed'] and a['source_hashes']==fingerprints(); "
         f"frozen_revision(HERE/'results/onboard', {name!r})")
trial.run(tree, "-c", check)
folders = []
for seed in plan["seeds"]:
    folder = trial.runs / f"{name}-{seed}-head-rgbd-shipment"
    if not (folder / "onboard-score.json").exists():
        if folder.exists() and any(folder.iterdir()):
            raise RuntimeError(f"An interrupted run is preserved at {folder}")
        trial.reserved(tree, "-m", "sim_kitting.fullstack.onboard_trials", folder,
                       "--cohort", name, "--seed", seed, "--profile", plan["profile"])
    if not (folder / "sensor-replay.json").is_file():
        trial.run(tree,"-m","sim_kitting.fullstack.onboard_replay",folder)
    folders.append(folder)
for folder in folders:
    receipt = study / (folder.name + "-views.json")
    if not receipt.is_file():
        trial.reserved(trial.live,study.parent/"nov29-all-cell-tag-comparison/view.py",folder,receipt)
