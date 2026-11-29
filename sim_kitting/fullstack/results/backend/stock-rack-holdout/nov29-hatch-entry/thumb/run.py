"""Test independent thumb positioning on the original tagged racks without changing the station."""
import json
from pathlib import Path
import shutil
import sys
import tempfile

study = Path(__file__).resolve().parent
sys.path.insert(0, str(study.parents[1] / "nov29-no-part-tags"))
import trial

plan = json.loads((study / "protocol.json").read_text())
name = plan["candidate"]
tree = trial.deployments / ("onboard-frozen-" + name)
trial.lease = trial.lease.with_name("2")
if not tree.exists():
    with tempfile.TemporaryDirectory(dir=trial.deployments) as scratch:
        staged = Path(scratch) / "tree"
        shutil.copytree(trial.deployments / ("onboard-frozen-" + plan["baseline"]), staged, symlinks=True, ignore=shutil.ignore_patterns("__pycache__"))
        folder = staged / "sim_kitting/fullstack"
        module = folder / "physics.py"
        src = module.read_text()
        for original, updated in json.loads((study / 'waypoint.json').read_text())['replacements']:
            assert src.count(original) == 1
            src = src.replace(original, updated)
        module.write_text(src)
        (folder / "results/onboard-audit.json").unlink()
        staged.rename(tree)
for seed in plan["seeds"]:
    original = trial.runs / f"{plan['baseline']}-{seed}-head-rgbd-shipment"
    result = study / f"first-thumb-{seed}.json"
    trial.run(tree, study / 'first_thumb_command.py', original, result)
    change = json.loads(result.read_text())['first_difference']
    assert change['source']==9 and change['phase_before']=='reach'
    assert change['max_abs_delta']['kp']==0 and change['max_abs_delta']['kd']==0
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
    baseline = trial.runs / f"{plan['baseline']}-{seed}-head-rgbd-shipment"
    for arm, case in ((plan['baseline'], baseline), (name, folder)):
        trial.run(tree, study/'hand_motion.py', case, study/f'{arm}-{seed}-thumb-motion.json')
    physical = study/f'physical-grasp-{seed}.json'
    gate = study/f'gate-audit-{seed}.json'
    trial.run(tree, study.parent/'grasp.py', folder, physical)
    trial.run(tree, study.parent/'closure/gate_audit.py', folder, gate)
    trial.run(tree, study/'target_motion.py', folder, gate, study/f'target-motion-{seed}.json')
    if 'reach' in json.loads(physical.read_text()):
        trial.run(tree, study.parent/'closure/pad_gaps.py', folder, gate, study/f'pad-gaps-{seed}.json')
    cases.append(folder)
    trial.run(tree, study.parents[1] / "nov29-persistent-orders/contacts.py", folder, study / (folder.name+"-contacts.json"))

for folder in cases:
    receipt = study / (folder.name + "-views.json")
    if not receipt.is_file():
        trial.reserved(trial.live, study.parents[1] / "nov29-all-cell-tag-comparison/view.py", folder, receipt)

trial.run(tree, study/'report.py')
