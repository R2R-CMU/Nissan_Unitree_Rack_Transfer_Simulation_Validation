"""Cache isolated physics settings and run a matched camera comparison and repeat."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import time
study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/"nov29-no-part-tags"))
import trial
trial.lease=trial.lease.with_name("1")
plan=json.loads((study/"paired-protocol.json").read_text())
while not (study/"all-2.json").is_file():time.sleep(2)
allruns=[json.loads((study/(n+".json")).read_text()) for n in ("all-1","all-2")]
assert allruns[0]["traces"]==allruns[1]["traces"] and all(x["overflow"]==0 for x in allruns)
records=[]
for before,name in plan["runs"]:
    tree=trial.deployments/("onboard-frozen-"+name)
    prototype=trial.deployments/("onboard-frozen-"+before)
    if not tree.exists():
        with tempfile.TemporaryDirectory(dir=trial.deployments) as tmp:
            root=Path(tmp)/"tree"
            shutil.copytree(prototype,root,symlinks=True,ignore=shutil.ignore_patterns("__pycache__"))
            code=root/"sim_kitting/fullstack"
            stepper=code/"warp_backend.py"
            src=stepper.read_text()
            needle="            self.model = mjw.put_model(model)"
            assert src.count(needle)==1
            stepper.write_text(src.replace(needle,needle+"\n            self.model.opt.deterministic = mjw.DeterminismType.ALL"))
            cycle=code/"warp_cycle.py"
            src=cycle.read_text()
            assert src.count("        guard_capacity=False,")==1
            assert src.count('        out["solver_capacity"] = {')==1
            cycle.write_text(src.replace("        guard_capacity=False,","        guard_capacity=True,").replace(
                '        out["solver_capacity"] = {','        out["determinism_flags"] = int(self.model.opt.deterministic)\n        out["solver_capacity"] = {').replace(
                '"compact-15" if self.guard_capacity else "full"','"full (monitored)"'))
            (code/"results/onboard-audit.json").unlink()
            root.rename(tree)
    if not (tree/"sim_kitting/fullstack/results/onboard-audit.json").is_file():
        trial.reserved(tree,"-m","sim_kitting.fullstack.onboard_qualification")
    check=("from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; "
           "from sim_kitting.fullstack.onboard_campaign import frozen_revision; import json; "
           "a=json.loads((HERE/'results/onboard-audit.json').read_text()); assert a['passed'] and a['source_hashes']==fingerprints(); "
           f"frozen_revision(HERE/'results/onboard', {name!r})")
    trial.run(tree,"-c",check)
    folder=trial.runs/f"{name}-{plan['seed']}-head-rgb-s08"
    if not (folder/"onboard-score.json").is_file():
        if folder.exists() and any(folder.iterdir()):raise RuntimeError(f"Preserving interrupted run {folder.name}")
        trial.reserved(tree,"-m","sim_kitting.fullstack.onboard_trials",folder,"--profile",plan["profile"],"--cohort",name,"--seed",plan["seed"],"--source",8)
    if not (folder/"sensor-replay.json").is_file():
        trial.run(tree,"-m","sim_kitting.fullstack.onboard_replay",folder)
    records.append(folder)
for folder in records:
    receipt=study/(folder.name+"-views.json")
    if not receipt.is_file():
        trial.reserved(trial.live,study.parent/"nov29-all-cell-tag-comparison/view.py",folder,receipt)
