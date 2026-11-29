"""Replay original motor decisions, observing the progress gate without changing a command."""
from concurrent.futures import ProcessPoolExecutor
import inspect
import json
from pathlib import Path
from textwrap import dedent
from unittest.mock import patch

from sim_kitting.fullstack import onboard_control, onboard_replay
from gate import blocked_entry

study = Path(__file__).resolve().parent
base = Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
plan = json.loads((study / "protocol.json").read_text())

def run(name):
    saved = study / "shadow" / (name + ".json")
    if saved.is_file():
        return json.loads(saved.read_text())
    events=[]
    seen=set()
    def observe(policy):
        sig=(policy.order_index,policy.phase_start)
        event=blocked_entry(policy)
        if event and sig not in seen:
            events.append(dict(order=1+policy.order_index, **event))
            seen.add(sig)
    cls=onboard_control.OnboardPolicy
    src=dedent(inspect.getsource(cls.update))
    needle="    # Gravity feedforward from robot-only FK"
    assert src.count(needle)==1
    scope=dict(vars(onboard_control), progress_observer=observe)
    exec(src.replace(needle,"    progress_observer(self)\n" + needle),scope)
    with patch.object(cls,"update",scope["update"]):
        proof=onboard_replay.replay(base/name)
    assert proof["passed"] and proof["max_command_delta"]==0
    score=json.loads((base/name/"onboard-score.json").read_text())
    result=dict(run=name, verified_replay=proof, placed=score["completed_without_help"],
                drops=score["drops"], needed_help=score["operator_interventions"],
                stop=score["stop"], elapsed_s=score["sim_seconds"], alarms=events)
    saved.write_text(json.dumps(result,indent=2)+"\n")
    print(name,result['placed'],events,flush=True)
    return result

if __name__=="__main__":
    cases=json.loads((study.parent/"nov29-no-part-tags/all-cells/results.json").read_text())
    names=[p["baseline"]["run"] for p in cases["pairs"]]
    for seed in (4219627971,589420883):
        names.append(f"stock-tags94-ba-{seed}-head-rgbd-s08")
    for seed in plan["seeds"]:
        names.append(f"stock-tags94-ba-{seed}-head-rgbd-shipment")
    assert len(set(names))==19
    (study/"shadow").mkdir(exist_ok=True)
    with ProcessPoolExecutor(max_workers=2) as pool:
        rows=list(pool.map(run,names))
    (study/"shadow-results.json").write_text(json.dumps(rows,indent=2)+"\n")
