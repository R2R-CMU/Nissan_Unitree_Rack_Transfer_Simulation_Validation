import difflib
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile
study=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('earlier',study.parent/'run.py'); prev=importlib.util.module_from_spec(spec);spec.loader.exec_module(prev)
runner=prev.runner;cfg=json.loads((study/'protocol.json').read_text())
original=prev.candidate;candidate=runner.deployments/('onboard-frozen-'+cfg['candidate'])
def freeze():
    if candidate.exists():return
    with tempfile.TemporaryDirectory(dir=runner.deployments) as w:
        tmp=Path(w)/'tree';shutil.copytree(original,tmp,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        f=tmp/'sim_kitting/fullstack/onboard_recovery.py'
        text=f.read_text()
        k="    def _withdraw_door(self):\n"
        prev.replace(f,k,(study/'aisle.py.txt').read_text()+k+"        if getattr(self, 'aisle_mode', None):\n            self._loaded_turn()\n            return\n")
        k="                    self.deferred_lift = False\n                    super()._goto('carry')\n"
        prev.replace(f,k,"                    self.deferred_lift = False\n                    self._start_loaded_turn(pose)\n")
        (study/'candidate.patch').write_text(''.join(difflib.unified_diff(text.splitlines(True),f.read_text().splitlines(True),'a/onboard_recovery.py','b/onboard_recovery.py')))
        (f.parent/'results/onboard-audit.json').unlink(missing_ok=True)
        tmp.rename(candidate)
if __name__=='__main__':
    freeze()
    if '--freeze' in sys.argv:sys.exit()
    audit=candidate/'sim_kitting/fullstack/results/onboard-audit.json'
    if not audit.exists():runner.reserved(candidate,'-m','sim_kitting.fullstack.onboard_qualification')
    runner.run(candidate,'-c',"from sim_kitting.fullstack.onboard_campaign import frozen_revision; from sim_kitting.fullstack.onboard_trials import HERE,fingerprints;import json;a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints();frozen_revision(HERE/'results/onboard',"+repr(cfg['candidate'])+")")
    for case in cfg['cases']:
        run=runner.run_folder(cfg['candidate'],case)
        if not (run/'onboard-score.json').is_file():
            if run.exists() and any(run.iterdir()):raise RuntimeError('Preserving incomplete order '+str(run))
            runner.reserved(candidate,'-m','sim_kitting.fullstack.onboard_trials',run,'--profile','head-rgbd','--source',case['source'],'--seed',case['seed'],'--cohort',cfg['candidate'])
        if not (run/'sensor-replay.json').is_file():runner.run(candidate,'-m','sim_kitting.fullstack.onboard_replay',run)
    for case in cfg['cases']:
        run=runner.run_folder(cfg['candidate'],case);out=study/(run.name+'-views.json')
        if not out.is_file():runner.reserved(runner.live,study.parent.parent/'nov29-all-cell-tag-comparison/view.py',run,out)
