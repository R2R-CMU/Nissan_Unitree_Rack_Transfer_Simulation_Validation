from pathlib import Path
import shutil
base=Path.home()/'.local/share/reel-to-real'
source=base/'onboard-frozen-top-combined-ag'; dest=base/'onboard-frozen-hatch-pinch-ai'
if dest.exists():raise SystemExit('Immutable source already exists')
shutil.copytree(source,dest,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dest/'sim_kitting/fullstack'
shutil.copy('/tmp/onboard_hatch_source.py', fs/'onboard_hatch_source.py')
def edit(name,before,after):
 p=fs/name;t=p.read_text();assert t.count(before)==1,(name,before);p.write_text(t.replace(before,after))
edit('onboard_control.py','            self.top_inspection=enable_top_inspection(self.policy)','''            self.top_inspection=enable_top_inspection(self.policy)
            from .onboard_hatch_source import enable_source_pinch
            self.source_pinch=enable_source_pinch(self.policy)''')
edit('onboard_control.py','return dict(top_receiver_recess=',"return dict(source_centered_faces=self.source_pinch.notes if self.top_receiver_recess else [], top_receiver_recess=")
edit('onboard_replay.py','        enable_top_inspection(policy)','''        enable_top_inspection(policy)
        from .onboard_hatch_source import enable_source_pinch
        enable_source_pinch(policy)''')
edit('onboard_trials.py',"policy = ('onboard_top_empty.py'","policy = ('onboard_hatch_source.py','onboard_top_empty.py'")
audit=fs/'results/onboard-audit.json'
if audit.exists():audit.unlink()
