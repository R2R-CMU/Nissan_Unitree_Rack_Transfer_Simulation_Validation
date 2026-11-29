"""Test both frozen optical setups without resetting the robot or inventory between moves."""
from hashlib import sha256
import json
from pathlib import Path
import sys
import time

study = Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent))
from run import candidate, control, worker
from compare import inventory


def run():
    import numpy as np
    from verify_layout import physics_signature
    from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
    plan=json.loads((study/"protocol.json").read_text())
    worker.lease=worker.lease.with_name("1")
    runs=[]
    pairs=[]
    for seed, directions in zip(plan["seeds"],plan["run_order"]):
        measures={}
        for key in directions:
            root={"control":control,"candidate":candidate}[key]
            folder=worker.runs/f"{plan[key]}-{seed}-head-rgb-shipment"
            if not (folder/"onboard-score.json").is_file():
                if folder.exists() and any(folder.iterdir()):
                    raise RuntimeError(f"Earlier run preserved at {folder}")
                worker.reserved(root,"-m","sim_kitting.fullstack.onboard_trials",folder,"--seed",seed,
                                "--profile","head-rgb","--cohort",plan[key])
            if not (folder/"sensor-replay.json").is_file():
                worker.run(root,"-m","sim_kitting.fullstack.onboard_replay",folder)
            s=json.loads((folder/"onboard-score.json").read_text())
            replay=json.loads((folder/"sensor-replay.json").read_text())
            assert replay["passed"] and replay["max_command_delta"]==0 and s["provenance"]["physics_resets"]==0
            assert s["requested"]==15 and len(s["by_order"])==15 and s["profile"]=="head-rgb"
            assert [r["source"] for r in s["by_order"]]==plan["order"]
            assert [r["destination"] for r in s["by_order"]]==plan["destination"]
            assert s["attempted"]==sum(r["attempted"] for r in s["by_order"])
            assert not list((folder/"sensors").glob("*depth*")) and len(surveyed_tag_corners())==13
            with np.load(folder/"trajectory.npz",allow_pickle=False) as trace:
                initial=sha256(b"".join(trace[k][0].tobytes() for k in ("qpos","qvel","ctrl"))).hexdigest()
            measures[key]={"score":s,"replay":replay,"initial_sha256":initial,"shape_sha256":physics_signature(folder/"scene.xml")["sha256"],
                           "fixtures":inventory(folder)}
            runs.append(folder)
            time.sleep(2)
        for k in ("initial_sha256","shape_sha256"):assert measures["control"][k]==measures["candidate"][k]
        assert measures["control"]["score"]["initial_pose"]==measures["candidate"]["score"]["initial_pose"]
        pairs.append({"seed":seed,**measures})
        (study/"pairs.json").write_text(json.dumps(pairs,indent=2)+"\n")
    for folder in runs:
        receipt=study/(folder.name+"-views.json")
        if not receipt.exists():
            worker.reserved(worker.live,study.parents[1]/"nov29-all-cell-tag-comparison/view.py",folder,receipt)
        time.sleep(2)


if __name__=="__main__":
    run()
