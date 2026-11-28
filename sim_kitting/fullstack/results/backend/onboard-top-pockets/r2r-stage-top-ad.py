from pathlib import Path
import json,shutil
base=Path.home()/'.local/share/reel-to-real';d=base/'onboard-frozen-top-receiver-ad';s=base/'onboard-frozen-l-clear'
if d.exists():raise RuntimeError('Frozen source exists')
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=d/'sim_kitting/fullstack'
p=fs/'onboard_top_receiver.py';p.write_text(Path('/tmp/r2r_top_fixture.py').read_text().replace('from sim_kitting.fullstack.onboard_fixture','from .onboard_fixture').replace('from sim_kitting.fullstack.compact_cell','from .compact_cell'))
def replace(fn,old,new):
 f=fs/fn;t=f.read_text();assert t.count(old)==1,(fn,old,t.count(old));f.write_text(t.replace(old,new))
replace('onboard_trials.py',"    policy = (","    policy = ('onboard_top_receiver.py',")
replace('onboard_trials.py',"'hatch_flange_clearance':False}","'hatch_flange_clearance':False,'top_receiver_recess':False}")
replace('onboard_control.py','hatch_flange_clearance=False,**kwargs):','hatch_flange_clearance=False,top_receiver_recess=False,**kwargs):')
replace('onboard_control.py','        self.sensor_profile = sensor_profile','        self.top_receiver_recess=top_receiver_recess\n        self.sensor_profile = sensor_profile')
replace('onboard_control.py','        if self.sensor_profile == \'head-wrist-rgbd\':',"""        if self.top_receiver_recess:
            from .onboard_top_receiver import hatch_top_receiver
            xml=hatch_top_receiver(xml,slot=2,cutout=True)
        if self.sensor_profile == 'head-wrist-rgbd':""")
replace('onboard_control.py','        return dict(profile=self.sensor_profile','        return dict(top_receiver_recess=self.top_receiver_recess,profile=self.sensor_profile')
p=fs/'onboard-settings.json';p.write_text(json.dumps({**json.loads(p.read_text()),'top_receiver_recess':True},indent=2)+'\n')
p=fs/'results/onboard-audit.json'
if p.exists():p.unlink()
