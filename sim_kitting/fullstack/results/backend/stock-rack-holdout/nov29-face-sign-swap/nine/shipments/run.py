"""Run one complete physical work order per seed. Existing 13-sign controls are immutable."""
import json
import sys
from hashlib import sha256
from pathlib import Path
import numpy as np

study=Path(__file__).resolve().parent
archive=study.parents[2]
sys.path[:0]=[str(archive/"nov29-head-rgb-min-tags"),str(archive/"nov29-tag-layout")]
import worker
from verify_layout import physics_signature
read=lambda p:json.loads(p.read_text())
plan=read(study/"protocol.json")

def run(index):
    seed=plan["seeds"][index]
    worker.lease=worker.lease.with_name(str(index))
    folders=[worker.runs/f"{plan[k]}-{seed}-head-rgb-shipment" for k in ("control","candidate")]
    original,target=folders
    tree=worker.deploy/("onboard-frozen-"+plan["candidate"])
    worker.run(tree,"-c","from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners; from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE; "+f"assert sorted(surveyed_tag_corners())=={plan['candidate_ids']}; frozen_revision(HERE/'results/onboard',{plan['candidate']!r})")
    assert (original/"sensor-replay.json").is_file()
    if not (target/"onboard-score.json").is_file():
        assert not (target.is_dir() and any(target.iterdir())), "Preserve incomplete trial"
        worker.reserved(tree,"-m","sim_kitting.fullstack.onboard_trials",target,"--seed",seed,"--cohort",plan["candidate"],"--profile","head-rgb")
    if not (target/"sensor-replay.json").is_file():worker.run(tree,"-m","sim_kitting.fullstack.onboard_replay",target)
    arms=[]
    for f in folders:
        score=read(f/"onboard-score.json"); replay=read(f/"sensor-replay.json")
        assert replay["passed"] and replay["max_command_delta"]==0 and score["provenance"]["physics_resets"]==0
        rows=score["by_order"]
        assert score["requested"]==15 and score["attempted"]==sum(r["attempted"] for r in rows)
        assert [r["source"] for r in rows]==plan["order"] and [r["destination"] for r in rows]==plan["destination"]
        assert score["completed_without_help"]==sum(r["accepted"] and not r["operator_intervention"] for r in rows)
        assert all(v["camera"]=="head" and not v.get("depth") for v in read(f/"sensors/exposures.json"))
        with np.load(f/"trajectory.npz") as trace:
            first=sha256(b"".join(trace[k][0].tobytes() for k in ("qpos","qvel","ctrl"))).hexdigest()
        arms.append(dict(score=score,replay=replay,initial_sha256=first,physics_signature=physics_signature(f/"scene.xml")["sha256"]))
    assert all(arms[0][k]==arms[1][k] for k in ("initial_sha256","physics_signature"))
    assert arms[0]["score"]["initial_pose"]==arms[1]["score"]["initial_pose"]
    temp=study/f"pair-{seed}.writing";temp.write_text(json.dumps(dict(seed=seed,control=arms[0],candidate=arms[1]),indent=2)+"\n");temp.replace(temp.with_suffix(".json"))
    receipt=study/(target.name+"-views.json")
    if not receipt.exists():
        tmp=receipt.with_suffix(".writing"); worker.reserved(worker.live,archive/"nov29-all-cell-tag-comparison/view.py",target,tmp);tmp.replace(receipt)
if __name__=="__main__":run(int(sys.argv[1]))
