from pathlib import Path
import shutil,json
root=Path.home()/'.local/share/reel-to-real'
src=root/'onboard-frozen-source-footing-an';dst=root/'onboard-frozen-stock-release-ao'
if dst.exists():raise SystemExit('Refusing to overwrite frozen release-gate source')
shutil.copytree(src,dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dst/'sim_kitting/fullstack'
shutil.copy('/tmp/onboard_hatch_open_gate.py',fs/'onboard_hatch_open_gate.py')
def edit(fn,old,new):
    p=fs/fn;t=p.read_text();assert t.count(old)==1,(fn,old);p.write_text(t.replace(old,new))
edit('onboard_control.py','            self.source_pull=enable_hatch_withdrawal(self.policy,self.source_pinch)','''            self.source_pull=enable_hatch_withdrawal(self.policy,self.source_pinch)
            from .onboard_hatch_open_gate import enable_hatch_open_gate
            self.hatch_open_gate=enable_hatch_open_gate(self.policy)''')
edit('onboard_control.py','return dict(source_withdrawal=',"return dict(preopen_height_checks=self.hatch_open_gate.notes if self.top_receiver_recess else [], source_withdrawal=")
edit('onboard_replay.py','        enable_hatch_withdrawal(policy,enable_source_pinch(policy))','''        enable_hatch_withdrawal(policy,enable_source_pinch(policy))
        from .onboard_hatch_open_gate import enable_hatch_open_gate
        enable_hatch_open_gate(policy)''')
edit('onboard_trials.py',"policy = ('onboard_hatch_withdrawal.py'","policy = ('onboard_hatch_open_gate.py','onboard_hatch_withdrawal.py'")
audit=fs/'results/onboard-audit.json';audit.unlink(missing_ok=True)
