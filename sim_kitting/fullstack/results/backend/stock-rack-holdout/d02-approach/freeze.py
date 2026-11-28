"""Create an isolated candidate from the stock AM snapshot."""
from pathlib import Path
import os, shutil, tempfile
source=Path.home()/'.local/share/reel-to-real/onboard-frozen-stock-pilot-am'
target=source.with_name('onboard-frozen-stock-bpillar-aq2')
if target.exists(): raise SystemExit('AQ already exists')
with tempfile.TemporaryDirectory(dir=source.parent) as stage:
    tree=Path(stage)/'repo'
    shutil.copytree(source,tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
    fs=tree/'sim_kitting/fullstack'
    shutil.copy(Path(__file__).with_name('onboard_bpillar_entry.py'),fs)
    def edit(fname,old,new):
        p=fs/fname;t=p.read_text();assert t.count(old)==1,(p,old);p.write_text(t.replace(old,new))
    edit('onboard_control.py','            self.source_pull=enable_hatch_withdrawal(self.policy,self.source_pinch)','''            self.source_pull=enable_hatch_withdrawal(self.policy,self.source_pinch)
            from .onboard_bpillar_entry import enable_pillar_entry
            self.pillar_entry=enable_pillar_entry(self.policy)''')
    edit('onboard_control.py','return dict(source_withdrawal=',"return dict(pillar_approach=self.pillar_entry.notes if self.top_receiver_recess else [],source_withdrawal=")
    edit('onboard_replay.py','        enable_hatch_withdrawal(policy,enable_source_pinch(policy))','''        enable_hatch_withdrawal(policy,enable_source_pinch(policy))
        from .onboard_bpillar_entry import enable_pillar_entry
        enable_pillar_entry(policy)''')
    edit('onboard_trials.py',"policy = ('onboard_hatch_withdrawal.py'","policy = ('onboard_bpillar_entry.py','onboard_hatch_withdrawal.py'")
    (fs/'results/onboard-audit.json').unlink(missing_ok=True)
    os.rename(tree,target)
print(target)
