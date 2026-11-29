import json,os,shutil,tempfile
from pathlib import Path
study=Path(__file__).resolve().parent;p=json.loads((study/'handoff-protocol.json').read_text());base=Path.home()/'.local/share/reel-to-real';target=base/p['candidate_tree']
if not target.exists():
 with tempfile.TemporaryDirectory(dir=base) as t:
  tree=Path(t)/'tree';shutil.copytree(base/p['control_tree'],tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=tree/'sim_kitting/fullstack';withdrawal=fs/'onboard_hatch_withdrawal.py';s=withdrawal.read_text();old='    policy._run_task_policy = withdrawal.run';assert s.count(old)==1
  withdrawal.write_text(s.replace(old,'    from .onboard_hatch_handoff import HatchCarryTransition\n    transition = HatchCarryTransition(policy, grip, withdrawal.run)\n    policy._run_task_policy = transition.run if "wrist" in policy.cameras else withdrawal.run'));shutil.copyfile(study/'handoff.py',fs/'onboard_hatch_handoff.py');f=fs/'onboard_trials.py';s=f.read_text();old="policy = ('onboard_wrist_hatch.py'";assert s.count(old)==1;f.write_text(s.replace(old,"policy = ('onboard_hatch_handoff.py','onboard_wrist_hatch.py'"));(fs/'results/onboard-audit.json').unlink();os.rename(tree,target)
print(target)
