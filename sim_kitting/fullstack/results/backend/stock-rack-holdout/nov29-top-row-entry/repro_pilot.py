"""Disclosed reproducibility pilot: re-run one registered order's seed under a new run name (never overwrites the
registered run). Usage: repro_pilot.py <cohort> <seed>"""
import json, os, sys, importlib.util
from pathlib import Path
study=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('run',study/'run.py'); run=importlib.util.module_from_spec(spec); spec.loader.exec_module(run)
cohort,seed=sys.argv[1],int(sys.argv[2]); tree=run.tree(cohort); PROFILE=os.environ.get('R2R_PROFILE','head-rgb')
target=run.runs/f'{cohort}-repro-{seed}-{PROFILE}-shipment'
assert not (run.runs/target.name).exists() or not (target/'onboard-score.json').exists()
run.reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',target,'--profile',PROFILE,'--seed',seed,'--cohort',cohort)
s=json.loads((target/'onboard-score.json').read_text())
print(json.dumps(dict(run=target.name,attempted=s['attempted'],unaided=s['completed_without_help'],drops=s['drops'],stop=s['stop'],sim_seconds=s['sim_seconds'])))
