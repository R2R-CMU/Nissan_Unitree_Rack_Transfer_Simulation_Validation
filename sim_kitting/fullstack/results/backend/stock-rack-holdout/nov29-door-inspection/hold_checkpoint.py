"""Test the painted flange at the existing, stationary receiver check before moving the hand."""
import shutil
import sys
import tempfile
from pathlib import Path
from experiment import study, runner

name='door-triangle-hold-bh'
tree=runner.deployments/('onboard-frozen-'+name)
def freeze():
    if tree.exists():return
    with tempfile.TemporaryDirectory(dir=runner.deployments) as stage:
        tmp=Path(stage)/'tree';shutil.copytree(runner.original,tmp,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        full=tmp/'sim_kitting/fullstack';file=full/'onboard_recovery.py';source=file.read_text()
        before='    def _inspect_held(self):'
        assert source.count(before)==1
        source=source.replace(before,(study/'triangle_method.py.txt').read_text()+'''
    def _inspect_held(self):
        pose = self._stock_inspect_held()
        if (pose is None and self.phase == 'carry' and self.nav.at_goal and
                self.part_type == 'back_door_finisher' and 'head' in self.camera_frames and self._bilateral()):
            return self._painted_door_pose()
        return pose

    def _stock_inspect_held(self):''')
        compile(source,str(file),'exec'); file.write_text(source);(full/'results/onboard-audit.json').unlink(missing_ok=True);tmp.rename(tree)

if __name__=='__main__':
    freeze()
    if '--freeze-only' in sys.argv:sys.exit(0)
    if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
        runner.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification')
    receipt=study/('checkpoint-'+name+'.json')
    if not receipt.is_file():
        runner.reserved(tree,study/'checkpoint.py',receipt)
