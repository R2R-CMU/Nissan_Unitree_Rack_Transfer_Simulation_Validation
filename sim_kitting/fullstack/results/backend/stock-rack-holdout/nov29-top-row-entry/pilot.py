"""Disclosed development pilots (throwaway seeds, never registered holdout cases). Usage: pilot.py <cohort> <label> <source>..."""
import hashlib, json, os, sys, importlib.util
from pathlib import Path
study=Path(__file__).resolve().parent
(study/'protocol.json').exists() or (study/'protocol.json').write_text(json.dumps(dict(profile='head-rgb',arms={},cases=[],lease=3)))
spec=importlib.util.spec_from_file_location('run',study/'run.py'); run=importlib.util.module_from_spec(spec); spec.loader.exec_module(run)
cohort,label=sys.argv[1],sys.argv[2]; tree=run.tree(cohort); PROFILE=os.environ.get('R2R_PROFILE','head-rgb')
if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
    assert run.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification').returncode==0
for source in map(int,sys.argv[3:]):
    seed=int.from_bytes(hashlib.sha256(f'reel-to-real/claude-lead/dev-pilot/{label}/S{source:02d}'.encode()).digest()[:4],'big')
    target=run.runs/f'{cohort}-pilot-{seed}-{PROFILE}-s{source:02d}'
    if not (target/'onboard-score.json').exists():
        run.reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',target,'--profile',PROFILE,'--seed',seed,'--source',source,'--cohort',cohort+'-pilot')
        run.run(tree,'-m','sim_kitting.fullstack.onboard_replay',target)
    s=json.loads((target/'onboard-score.json').read_text()); o=s['by_order'][0]
    with (study/'pilots.jsonl').open('a') as f: f.write(json.dumps(dict(profile=PROFILE,run=target.name,source=source,destination=o['destination'],family=o['family'],accepted=o['accepted'],drop=o['drop'],stop=o['stop'],cycle_s=o['cycle_seconds'],position_error_mm=o.get('position_error_mm'),angular_error_deg=o.get('angular_error_deg')))+'\n')
