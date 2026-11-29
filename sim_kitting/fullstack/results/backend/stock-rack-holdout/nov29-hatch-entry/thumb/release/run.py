from pathlib import Path
import json,sys
study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parents[2]/'nov29-no-part-tags'))
import trial
plan=json.loads((study/'protocol.json').read_text())
tree=trial.deployments/'onboard-frozen-stock-hatch-thumb-bn'
for branch in plan['arms']:
    if not (study/branch/'result.json').is_file():
        trial.reserved(tree,study/'checkpoint.py',branch,trial.runs/plan['source'])

    trial.run(tree,study/'replay.py',branch,trial.runs/plan['source'])
trial.run(tree,study/'geometry.py',trial.runs/plan['source'],study/'receiver.json')
trial.run(tree,study/'report.py',trial.runs/plan['source'])
