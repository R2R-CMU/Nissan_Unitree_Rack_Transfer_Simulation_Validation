"""Disclosed development pilot of a full 15-part order (throwaway seed). Usage: order_pilot.py <cohort> <label>"""
import hashlib, json, os, sys, importlib.util
from pathlib import Path
study=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('run',study/'run.py'); run=importlib.util.module_from_spec(spec); spec.loader.exec_module(run)
cohort,label=sys.argv[1],sys.argv[2]; tree=run.tree(cohort); PROFILE=os.environ.get('R2R_PROFILE','head-rgb')
if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
    assert run.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification').returncode==0
seed=int.from_bytes(hashlib.sha256(f'reel-to-real/claude-lead/dev-pilot/{label}/order'.encode()).digest()[:4],'big')
target=run.runs/f'{cohort}-pilot-{seed}-{PROFILE}-shipment'
if not (target/'onboard-score.json').exists():
    run.reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',target,'--profile',PROFILE,'--seed',seed,'--cohort',cohort+'-pilot')
    run.run(tree,'-m','sim_kitting.fullstack.onboard_replay',target)
s=json.loads((target/'onboard-score.json').read_text())
print(json.dumps(dict(run=target.name,attempted=s['attempted'],accepted=s['accepted'],unaided=s['completed_without_help'],drops=s['drops'],stop=s['stop'],sim_seconds=s['sim_seconds'])))
