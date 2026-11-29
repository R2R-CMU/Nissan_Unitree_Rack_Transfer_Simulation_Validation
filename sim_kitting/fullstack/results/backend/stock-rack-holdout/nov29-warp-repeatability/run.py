import json
from pathlib import Path
import sys
study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/"nov29-no-part-tags"))
import trial
trial.lease=trial.lease.with_name("1")
for label in json.loads((study/("awake-protocol.json" if "--awake" in sys.argv else "protocol.json")).read_text())["runs"]:
    if not (study/(label+".json")).is_file():
        trial.reserved(trial.original,study/"test_repeat.py",label)
