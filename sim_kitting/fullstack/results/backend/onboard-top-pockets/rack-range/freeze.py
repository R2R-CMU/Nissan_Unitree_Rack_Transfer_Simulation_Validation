import shutil,json
from pathlib import Path
base=Path.home()/'.local/share/reel-to-real'
s=base/'onboard-frozen-wrist-paired-ab';d=base/'onboard-frozen-rack-servo-ah'
assert not d.exists()
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=d/'sim_kitting/fullstack'
shutil.copyfile('/tmp/r2r-ah-src/onboard_range_servo.py',fs/'onboard_range_servo.py')
def sub(name,old,new):
    p=fs/name;t=p.read_text();assert t.count(old)==1;(p).write_text(t.replace(old,new))
sub('onboard_trials.py',"'wrist_paired_seat':False}","'wrist_paired_seat':False,'rack_range_servo':False}")
sub('onboard_trials.py','    policy = (',"    policy = ('onboard_range_servo.py',")
sub('onboard_control.py','wrist_paired_seat=False,**kwargs):','wrist_paired_seat=False,rack_range_servo=False,**kwargs):')
sub('onboard_control.py','        self.policy = policy(calibration_model','''        if rack_range_servo and wrist_paired_seat:
            from .onboard_range_servo import RackRangePolicy
            policy=RackRangePolicy
        self.policy = policy(calibration_model''')
p=fs/'onboard-settings.json';p.write_text(json.dumps({**json.loads(p.read_text()),'rack_range_servo':True},indent=2)+'\n')
(fs/'results/onboard-audit.json').unlink(missing_ok=True)
