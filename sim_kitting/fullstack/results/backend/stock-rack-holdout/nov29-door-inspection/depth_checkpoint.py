"""Give the stationary detector the raw, synchronized head depth actually recorded by the G1 bus."""
import shutil
import sys
import tempfile
from pathlib import Path
from experiment import study, runner
from hold_checkpoint import tree as rgb_only

name='door-triangle-depth-bi'
tree=runner.deployments/('onboard-frozen-'+name)
def freeze():
    if tree.exists():
        return
    with tempfile.TemporaryDirectory(dir=runner.deployments) as stage:
        tmp=Path(stage)/'tree'
        shutil.copytree(rgb_only,tmp,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        full=tmp/'sim_kitting/fullstack'
        optical=full/'onboard_top_empty.py'
        before="    def update(self,sample,frames):\n        p=self.p\n"
        after=before+"""        # The stock task uses RGB except when it verifies a released part.
        # Preserve the current registered head RGB-D exposure for the separate
        # carried-flange measurement. Stale frames and other cameras cannot enter it.
        p.door_sync_frame = frames.get('head') if p.phase == 'carry' else None
"""
        code=optical.read_text();assert code.count(before)==1;optical.write_text(code.replace(before,after))
        policy=full/'onboard_recovery.py';code=policy.read_text();before="        frame = self.camera_frames['head']\n        if frame.depth is None:"
        after="""        frame = getattr(self, 'door_sync_frame', None)
        if (frame is None or frame.depth is None or
                frame.timestamp != self.camera_frames['head'].timestamp):"""
        assert code.count(before)==1;policy.write_text(code.replace(before,after))
        (full/'results/onboard-audit.json').unlink(missing_ok=True)
        tmp.rename(tree)

if __name__=='__main__':
    freeze()
    if '--freeze-only' in sys.argv:
        sys.exit(0)
    if not (tree/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
        runner.reserved(tree,'-m','sim_kitting.fullstack.onboard_qualification')
    receipt=study/('checkpoint-'+name+'.json')
    if not receipt.is_file():
        runner.reserved(tree,study/'checkpoint.py',receipt)
