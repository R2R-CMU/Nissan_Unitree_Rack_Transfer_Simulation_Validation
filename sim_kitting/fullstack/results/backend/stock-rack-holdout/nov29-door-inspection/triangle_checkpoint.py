"""Isolate the second visual method on the predeclared held-part checkpoint."""
import shutil
import tempfile
from pathlib import Path
from experiment import study, candidate, runner

name = 'door-head-triangle-bg'
tree = runner.deployments/('onboard-frozen-'+name)
def freeze():
    if tree.exists():return
    with tempfile.TemporaryDirectory(dir=runner.deployments) as stage:
        tmp=Path(stage)/'tree';shutil.copytree(candidate,tmp,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        full=tmp/'sim_kitting/fullstack';file=full/'onboard_recovery.py';source=file.read_text()
        marker='    def _inspect_carried_door(self):'
        before="            pose = self._inspect_held()\n            if pose is not None and"
        assert source.count(marker)==source.count(before)==1
        source=source.replace(marker,(study/'triangle_method.py.txt').read_text()+marker).replace(before,
            "            pose = self._inspect_held()\n            if pose is None:\n                pose = self._painted_door_pose()\n            if pose is not None and")
        compile(source,str(file),'exec');file.write_text(source)
        (full/'results/onboard-audit.json').unlink(missing_ok=True)
        tmp.rename(tree)

if __name__=='__main__':
    freeze()
    if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
        runner.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification')
    receipt=study/('checkpoint-'+name+'.json')
    if not receipt.is_file():
        runner.reserved(tree,study/'checkpoint.py',receipt)
