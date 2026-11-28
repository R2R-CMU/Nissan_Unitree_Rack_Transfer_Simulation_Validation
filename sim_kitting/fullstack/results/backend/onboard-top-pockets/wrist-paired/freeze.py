from pathlib import Path
import json, shutil

root = Path.home()/'.local/share/reel-to-real'
source=root/'onboard-frozen-d'
dest=root/'onboard-frozen-wrist-paired-ab'
assert not dest.exists()
shutil.copytree(source,dest,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dest/'sim_kitting/fullstack'
shutil.copyfile('/tmp/r2r-ab-src/onboard_wrist_seat.py',fs/'onboard_wrist_seat.py')
def replace(name,old,new):
    p=fs/name; t=p.read_text(); assert t.count(old)==1
    p.write_text(t.replace(old,new))
replace('onboard_trials.py',"'serial_stock': False}","'serial_stock': False, 'wrist_paired_seat':False}")
replace('onboard_trials.py',"    policy = (","    policy = ('onboard_wrist_seat.py',")
replace('onboard_control.py',"inspection_recovery=False,serial_stock=False,**kwargs):","inspection_recovery=False,serial_stock=False,wrist_paired_seat=False,**kwargs):")
replace('onboard_control.py',"        self.policy = policy(calibration_model", """        if wrist_paired_seat and inspection_recovery:
            from .onboard_wrist_seat import WristSeatInspectionPolicy
            policy = WristSeatInspectionPolicy
        self.policy = policy(calibration_model""")
p=fs/'onboard-settings.json';p.write_text(json.dumps({**json.loads(p.read_text()),'wrist_paired_seat':True},indent=2)+'\n')
(fs/'results/onboard-audit.json').unlink(missing_ok=True)
