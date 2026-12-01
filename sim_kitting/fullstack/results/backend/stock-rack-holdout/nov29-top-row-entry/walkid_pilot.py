"""Development identification run: scripted walk requests (R2R_DEV_CMD_SCRIPT=1), single order. Usage: walkid_pilot.py <cohort> <label> <n>"""
import hashlib, json, os, sys, importlib.util
from pathlib import Path
study=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('run',study/'run.py'); run=importlib.util.module_from_spec(spec); spec.loader.exec_module(run)
cohort,label,n=sys.argv[1],sys.argv[2],int(sys.argv[3]); tree=run.tree(cohort); os.environ['R2R_DEV_CMD_SCRIPT']='1'
if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
    env=os.environ.pop('R2R_DEV_CMD_SCRIPT'); assert run.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification').returncode==0; os.environ['R2R_DEV_CMD_SCRIPT']=env
for k in range(n):
    seed=int.from_bytes(hashlib.sha256(f'reel-to-real/claude-lead/dev-pilot/{label}/walkid-{k}'.encode()).digest()[:4],'big')
    target=run.runs/f"{cohort}-walkid{os.environ.get('R2R_DEV_POSTURE','')}{'stance' if os.environ.get('R2R_DEV_STANCE') else ''}-{seed}-head-wrist-rgbd-s08"
    if not (target/'onboard-score.json').exists():
        run.reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',target,'--profile','head-wrist-rgbd','--seed',seed,'--source',8,'--cohort',cohort+'-walkid')
    print(target.name,flush=True)
