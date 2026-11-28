"""Use the independent industrial acceptance criteria on the human-taught hand posture."""

from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import json
import sys
from hashlib import sha256

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "evaluation"))
from evaluate import cases, execute, summarize


def task(arg):
    case, profile = arg
    return execute(case, 0.04, 100.0, workcell="industrial", grip_profile=profile)


def main():
    p = HERE.parent / "demonstrations/examples/taught_grasp.json"
    profile = json.loads(p.read_text())
    all_cases = [
        case for case in cases("taught-grip-01", 30) if case.cohort == "nominal"
    ]
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(task, [(x, profile) for x in all_cases]))
    out = HERE / "results"
    (out / "taught_grasp_trials.jsonl").write_text(
        "".join(json.dumps(x) + "\n" for x in rows)
    )
    result = {
        "workcell": "industrial",
        "human_videos": 1,
        "training_scope": "Three relative finger closure targets from one human cup grasp. Arm motion and task logic remain code.",
        "grasp_profile_sha256": sha256(p.read_bytes()).hexdigest(),
        "profile": profile,
        "summary": summarize(rows),
    }
    (out / "taught_grasp.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result["summary"]["nominal_transfer"])


if __name__ == "__main__":
    main()
