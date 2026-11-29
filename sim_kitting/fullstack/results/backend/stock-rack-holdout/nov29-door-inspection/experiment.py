"""Freeze, qualify and evaluate the destination inspection, preserving all existing cohorts."""
import importlib.util
import json
from pathlib import Path
import shutil
import tempfile

study = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('station_runner', study.parent/'nov29-no-part-tags/trial.py')
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)
runner.lease = runner.lease.with_name('1')
cfg = json.loads((study/'protocol.json').read_text())
candidate = runner.deployments/('onboard-frozen-' + cfg['candidate'])

def freeze():
    if candidate.exists():
        return
    with tempfile.TemporaryDirectory(dir=runner.deployments) as tmp:
        root = Path(tmp)/'tree'
        shutil.copytree(runner.original, root, symlinks=True, ignore=shutil.ignore_patterns('__pycache__'))
        folder = root/'sim_kitting/fullstack'
        policy = folder/'onboard_recovery.py'
        source = policy.read_text()
        changes = {
            '        self.grasp_correction=np.zeros(3)': '        self.door_inspected = False\n        self.grasp_correction=np.zeros(3)',
            '    def _fail(self,reason):\n': (study/'inspection_method.py.txt').read_text()+"""    def _fail(self,reason):
        if (reason == 'load_observation_missing' and self.phase == 'carry' and
                self.part_type == 'back_door_finisher' and not self.door_inspected and
                self._bilateral()):
            self._begin_door_inspection()
            return
""",
            "    def _run_task_policy(self):\n":"""    def _run_task_policy(self):
        if self.phase == 'inspect_carried_door':
            self._inspect_carried_door()
            return
"""
        }
        for before, after in changes.items():
            assert source.count(before) == 1
            source = source.replace(before, after)
        compile(source, str(policy), 'exec')
        policy.write_text(source)
        (folder/'results/onboard-audit.json').unlink(missing_ok=True)
        root.rename(candidate)

if __name__ == '__main__':
    freeze()
    if not (candidate/'sim_kitting/fullstack/results/onboard-audit.json').exists():
        runner.reserved(candidate, '-m','sim_kitting.fullstack.onboard_qualification')
    runner.run(candidate, '-c', "from sim_kitting.fullstack.onboard_campaign import frozen_revision;from sim_kitting.fullstack.onboard_trials import HERE, fingerprints;import json;a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints();frozen_revision(HERE/'results/onboard',"+repr(cfg['candidate'])+")")
    for case in cfg['cases']:
        folder = runner.run_folder(cfg['candidate'],case)
        if not (folder/'onboard-score.json').exists():
            if folder.exists() and any(folder.iterdir()):
                raise RuntimeError(f'An incomplete run already exists in {folder}.')
            runner.reserved(candidate,'-m','sim_kitting.fullstack.onboard_trials',folder,'--profile',cfg['profile'],
                            '--source',case['source'],'--seed',case['seed'],'--cohort',cfg['candidate'])
        if not (folder/'sensor-replay.json').exists():
            runner.run(candidate,'-m','sim_kitting.fullstack.onboard_replay',folder)
    for case in cfg['cases']:
        for label in (cfg['candidate'],cfg['control']):
            folder=runner.run_folder(label,case)
            runner.reserved(runner.live,study.parent/'nov29-all-cell-tag-comparison/view.py',folder,study/(folder.name+'-views.json'))
