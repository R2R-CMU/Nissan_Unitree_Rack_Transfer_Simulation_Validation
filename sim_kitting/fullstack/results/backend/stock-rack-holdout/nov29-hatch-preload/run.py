"""Run the three registered physics orders, replay their sensors and verify every film."""
from pathlib import Path
import hashlib
import json
import shutil
import sys
import tempfile

study = Path(__file__).resolve().parent
stock = study.parent
sys.path.insert(0,str(stock/'nov29-no-part-tags'))
import trial

plan = json.loads((study/'protocol.json').read_text())
control = trial.deployments/('onboard-frozen-'+plan['control'])
candidate = trial.deployments/('onboard-frozen-'+plan['candidate'])
module = Path('sim_kitting/fullstack/onboard_hatch_withdrawal.py')
original = (control/module).read_text()
needle = '    policy._run_task_policy = withdrawal.run'
assert original.count(needle) == 1
src = original.replace(needle,needle+'\n    policy.hatch_preload = HatchPreload(policy)\n    policy.update = policy.hatch_preload.update')+'\n\n'+(study/'grip.py').read_text()
if not candidate.exists():
    with tempfile.TemporaryDirectory(dir=trial.deployments) as tmp:
        tree = Path(tmp)/'tree'
        shutil.copytree(control,tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        (tree/module).write_text(src)
        (tree/'sim_kitting/fullstack/results/onboard-audit.json').unlink()
        tree.rename(candidate)
assert (candidate/module).read_text() == src
(study/'controller.sha256').write_text(hashlib.sha256(src.encode()).hexdigest()+'  '+str(module)+'\n')
audit = candidate/'sim_kitting/fullstack/results/onboard-audit.json'
if not audit.exists():
    trial.reserved(candidate,'-m','sim_kitting.fullstack.onboard_qualification')
revision = ("from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; from sim_kitting.fullstack.onboard_campaign import frozen_revision; import json; "
            "a=json.loads((HERE/'results/onboard-audit.json').read_text()); assert a['passed'] and a['source_hashes']==fingerprints(); "
            f"frozen_revision(HERE/'results/onboard',{plan['candidate']!r})")
trial.run(candidate,'-c',revision)
for case in plan['cases']:
    folder = trial.run_folder(plan['candidate'],case)
    if not (folder/'onboard-score.json').exists():
        if folder.exists() and any(folder.iterdir()):
            raise RuntimeError('Preserved partial run at '+str(folder))
        trial.reserved(candidate,'-m','sim_kitting.fullstack.onboard_trials',folder,'--source',case['source'],
                       '--seed',case['seed'],'--profile',plan['profile'],'--cohort',plan['candidate'])
    if not (folder/'sensor-replay.json').exists():
        trial.run(candidate,'-m','sim_kitting.fullstack.onboard_replay',folder)
for case in plan['cases']:
    folder = trial.run_folder(plan['candidate'],case)
    receipt = study/(folder.name+'-views.json')
    if not receipt.exists():
        trial.reserved(trial.live,stock/'nov29-all-cell-tag-comparison/view.py',folder,receipt)

# Rebuild all derived evidence for a clean reproduction without rerunning an order.
for case in plan['cases']:
    for key in ('control','candidate'):
        folder=trial.run_folder(plan[key],case)
        proof=study/(folder.name+'-evidence.json')
        if not proof.exists():
            trial.run(candidate,study/'evidence.py',folder,proof)
        surfaces=study/(folder.name+'-surfaces.json')
        if not surfaces.exists():
            trial.run(candidate,study/'retention.py',folder,surfaces)
        cues=study/(folder.name+'-cues.json')
        if not cues.exists():
            trial.run(candidate,study/'loss_cues.py',folder,surfaces,cues)
trial.run(candidate,study/'report.py')
