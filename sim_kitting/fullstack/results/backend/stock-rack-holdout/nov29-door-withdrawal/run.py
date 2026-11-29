"""Build the isolated candidate and exercise normal full orders and recording routes."""
import difflib
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile

study = Path(__file__).resolve().parent
loader = importlib.util.spec_from_file_location('station_runner', study.parent/'nov29-no-part-tags/trial.py')
runner = importlib.util.module_from_spec(loader)
loader.loader.exec_module(runner)
cfg = json.loads((study/'protocol.json').read_text())
runner.lease = runner.lease.with_name('1')
original = runner.deployments/('onboard-frozen-'+cfg['control'])
candidate = runner.deployments/('onboard-frozen-'+cfg['candidate'])
def replace(file, before, after):
    src=file.read_text()
    assert src.count(before)==1, before
    changed=src.replace(before,after)
    compile(changed,str(file),'exec')
    file.write_text(changed)
def freeze():
    if candidate.exists(): return
    with tempfile.TemporaryDirectory(dir=runner.deployments) as work:
        tree=Path(work)/'tree'
        shutil.copytree(original,tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        target=tree/'sim_kitting/fullstack'
        p=target/'onboard_recovery.py'
        point='    def _goto(self,phase):\n'
        replace(p,point,(study/'movement.py.txt').read_text()+point+"        if phase == 'carry' and self.phase == 'extract' and self.part_type == 'back_door_finisher':\n            self._begin_door_withdrawal()\n            return\n")
        point='    def _run_task_policy(self):\n'
        replace(p,point,point+"        if self.phase == 'inspect_load' and self.part_type == 'back_door_finisher':\n            self._withdraw_door()\n            return\n")
        p=target/'onboard_top_empty.py'
        replace(p,"p.phase == 'carry' else None","p.phase in ('carry','inspect_load') else None")
        changed=[]
        for name in ('onboard_recovery.py','onboard_top_empty.py'):
            a=original/'sim_kitting/fullstack'/name; b=target/name
            changed.extend(difflib.unified_diff(a.read_text().splitlines(True),b.read_text().splitlines(True),'a/'+name,'b/'+name))
        (study/'candidate.patch').write_text(''.join(changed))
        (target/'results/onboard-audit.json').unlink(missing_ok=True)
        tree.rename(candidate)
if __name__=='__main__':
    freeze()
    if '--freeze' in sys.argv:sys.exit()
    audit=candidate/'sim_kitting/fullstack/results/onboard-audit.json'
    if not audit.exists():runner.reserved(candidate,'-m','sim_kitting.fullstack.onboard_qualification')
    runner.run(candidate,'-c',"from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints;import json;a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints();frozen_revision(HERE/'results/onboard',"+repr(cfg['candidate'])+")")
    for case in cfg['cases']:
        folder=runner.run_folder(cfg['candidate'],case)
        if not (folder/'onboard-score.json').is_file():
            if folder.exists() and any(folder.iterdir()):raise RuntimeError(f'Preserved unfinished run {folder}')
            runner.reserved(candidate,'-m','sim_kitting.fullstack.onboard_trials',folder,'--profile',cfg['profile'],'--source',case['source'],'--seed',case['seed'],'--cohort',cfg['candidate'])
        if not (folder/'sensor-replay.json').is_file():runner.run(candidate,'-m','sim_kitting.fullstack.onboard_replay',folder)
    for case in cfg['cases']:
        folder=runner.run_folder(cfg['candidate'],case)
        if not (study/(folder.name+'-views.json')).exists():
            runner.reserved(runner.live,study.parent/'nov29-all-cell-tag-comparison/view.py',folder,study/(folder.name+'-views.json'))
