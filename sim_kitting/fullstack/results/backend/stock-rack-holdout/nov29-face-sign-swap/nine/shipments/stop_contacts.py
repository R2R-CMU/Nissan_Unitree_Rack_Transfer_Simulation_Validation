from pathlib import Path
import json
import sys
study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parents[2]/"nov29-13-tag-full-rack"))
from grasp_at_stop import inspect,runs,failure_types
p=json.loads((study/"protocol.json").read_text())
out=[]
for cohort in (p["control"],p["candidate"]):
    for seed in p["seeds"]:
        folder=runs/f"{cohort}-{seed}-head-rgb-shipment"
        score=json.loads((folder/"onboard-score.json").read_text())
        if score["stop"] in failure_types:out.append(inspect(folder))
(study/"terminal-load.json").write_text(json.dumps(out,indent=2)+"\n")
for x in out:print(x["run"],x["source"],x["independent_terminal_state"],x["relative_position_span_mm"])
