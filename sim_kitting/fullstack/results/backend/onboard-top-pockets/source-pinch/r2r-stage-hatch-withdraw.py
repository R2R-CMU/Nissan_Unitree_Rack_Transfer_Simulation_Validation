from pathlib import Path
import shutil
base=Path.home()/'.local/share/reel-to-real'
source=base/'onboard-frozen-hatch-pinch-ai'; dest=base/'onboard-frozen-hatch-withdraw-aj'
if dest.exists():raise SystemExit('Immutable source already exists')
shutil.copytree(source,dest,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dest/'sim_kitting/fullstack'
shutil.copy('/tmp/onboard_hatch_withdrawal.py',fs/'onboard_hatch_withdrawal.py')
def edit(name,before,after):
 p=fs/name;t=p.read_text();assert t.count(before)==1,(name,before);p.write_text(t.replace(before,after))
edit('onboard_control.py','            self.source_pinch=enable_source_pinch(self.policy)','''            self.source_pinch=enable_source_pinch(self.policy)
            from .onboard_hatch_withdrawal import enable_hatch_withdrawal
            self.source_pull=enable_hatch_withdrawal(self.policy,self.source_pinch)''')
edit('onboard_control.py','return dict(source_centered_faces=',"return dict(source_withdrawal=self.source_pull.notes if self.top_receiver_recess else [], source_centered_faces=")
edit('onboard_replay.py','        enable_source_pinch(policy)','''        from .onboard_hatch_withdrawal import enable_hatch_withdrawal
        enable_hatch_withdrawal(policy,enable_source_pinch(policy))''')
edit('onboard_trials.py',"policy = ('onboard_hatch_source.py'","policy = ('onboard_hatch_withdrawal.py','onboard_hatch_source.py'")
audit=fs/'results/onboard-audit.json'
if audit.exists():audit.unlink()
