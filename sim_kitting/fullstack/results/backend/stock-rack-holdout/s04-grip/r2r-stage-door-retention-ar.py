from pathlib import Path
import shutil,json
root=Path.home()/'.local/share/reel-to-real';src=root/'onboard-frozen-stock-pilot-am';dst=root/'onboard-frozen-door-retention-ar'
if dst.exists():raise SystemExit('Frozen source exists')
shutil.copytree(src,dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dst/'sim_kitting/fullstack'; opts=json.loads((fs/'onboard-settings.json').read_text());assert opts['original_d03_receiver'] and not opts['hatch_flange_clearance']
shutil.copy('/tmp/onboard_door_grip.py',fs/'onboard_door_grip.py')
def edit(fn,a,b):
 p=fs/fn;t=p.read_text();assert t.count(a)==1,(fn,a);p.write_text(t.replace(a,b))
edit('onboard_control.py','        self.nav = self.policy.nav','''        from .onboard_door_grip import enable_door_grip
        self.door_grip=enable_door_grip(self.policy)
        self.nav = self.policy.nav''')
edit('onboard_control.py','return dict(source_withdrawal=',"return dict(door_grip=self.door_grip.notes,source_withdrawal=")
edit('onboard_replay.py',"    image_dir=folder/'sensors'", "    from .onboard_door_grip import enable_door_grip\n    enable_door_grip(policy)\n    image_dir=folder/'sensors'")
edit('onboard_trials.py',"policy = ('onboard_hatch_withdrawal.py'","policy = ('onboard_door_grip.py','onboard_hatch_withdrawal.py'")
(fs/'results/onboard-audit.json').unlink(missing_ok=True)
