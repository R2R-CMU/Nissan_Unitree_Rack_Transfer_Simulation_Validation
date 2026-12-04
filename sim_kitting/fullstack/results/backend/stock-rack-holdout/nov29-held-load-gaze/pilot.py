"""One disclosed wiring pilot of the gaze cohort on a throwaway seed (not part of the registered cases)."""
import hashlib, json, sys
from pathlib import Path
sys.argv=[sys.argv[0]]
import importlib.util
spec=importlib.util.spec_from_file_location('run',Path(__file__).with_name('run.py'))
study=Path(__file__).resolve().parent
(study/'protocol.json').exists() or (study/'protocol.json').write_text(json.dumps(dict(profile='head-rgb',arms={},cases=[],lease=3)))
run=importlib.util.module_from_spec(spec); spec.loader.exec_module(run)
cohort='stock-wbgaze-bv'; seed=int.from_bytes(hashlib.sha256(b'reel-to-real/claude-lead/held-load-gaze/pilot/S02').digest()[:4],'big')
tree=run.tree(cohort)
if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
    assert run.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification').returncode==0
target=run.runs/f'{cohort}-pilot-{seed}-head-rgb-s02'
print(run.reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',target,'--profile','head-rgb','--seed',seed,'--source',2,'--cohort',cohort+'-pilot').returncode, target)
print(run.run(tree,'-m','sim_kitting.fullstack.onboard_replay',target).returncode)
