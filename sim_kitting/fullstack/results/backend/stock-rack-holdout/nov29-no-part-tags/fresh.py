"""Alternate order of matched new starts on the same two immutable experimental trees."""
import json
from trial import candidate, live, original, protocol, reserved, run, run_folder, study

plan=json.loads((study/"fresh-protocol.json").read_text())
items=[]
for i,order in enumerate(plan["cases"]):
    arms=[(original,protocol["control"]),(candidate,protocol["candidate"])]
    for tree,label in (arms if i==0 else reversed(arms)):
        folder=run_folder(label,order)
        if not (folder/"onboard-score.json").exists():
            if folder.exists() and any(folder.iterdir()):
                raise RuntimeError("Retained incomplete trial at "+str(folder))
            reserved(tree,"-m","sim_kitting.fullstack.onboard_trials",folder,"--profile","head-rgbd",
                     "--source",8,"--seed",order["seed"],"--cohort",label)
        if not (folder/"sensor-replay.json").exists():
            run(tree,"-m","sim_kitting.fullstack.onboard_replay",folder)
        items.append(folder)
    run(candidate,study/"evidence.py",run_folder(arms[0][1],order),run_folder(arms[1][1],order),study/f"fresh-{i+1}.json")
for folder in items:
    reserved(live,study.parent/"nov29-all-cell-tag-comparison/view.py",folder,study/(folder.name+"-views.json"))
