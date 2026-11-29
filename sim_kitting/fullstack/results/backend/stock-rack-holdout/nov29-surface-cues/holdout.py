"""Run the independently registered comparison after freezing the reduced-cue controller."""
from hashlib import sha256
import json

from run import candidate, control, spec, study, worker


def collect():
    plan = json.loads((study / "prospective.json").read_text())
    [case] = plan["cases"]
    seed = case["seed"]
    assert seed == int.from_bytes(sha256(plan["seed_derivation"].split("of: ")[1].encode()).digest()[:4],"big")
    assert (study / "2554518947.json").is_file()
    folders = []
    for tree, cohort in zip((control, candidate),plan["cohorts"]):
        assert (tree / "sim_kitting/fullstack/results/onboard-audit.json").is_file()
        folder = worker.runs / f"{cohort}-{seed}-head-rgb-s08"
        folders.append(folder)
        if not (folder / "onboard-score.json").is_file():
            if folder.exists() and any(folder.iterdir()):
                raise RuntimeError(f"Incomplete physical run retained: {folder}")
            worker.reserved(tree, "-m", "sim_kitting.fullstack.onboard_trials", folder,
                            "--source", 8, "--seed", seed, "--profile", spec["profile"], "--cohort", cohort)
        if not (folder / "sensor-replay.json").is_file():
            worker.run(tree, "-m", "sim_kitting.fullstack.onboard_replay", folder)
    worker.run(candidate, study / "compare.py", *folders)
    for folder in folders:
        receipt = study / (folder.name + "-views.json")
        if not receipt.exists():
            worker.reserved(worker.live, study.parent / "nov29-all-cell-tag-comparison/view.py", folder, receipt)


if __name__ == "__main__":
    collect()
