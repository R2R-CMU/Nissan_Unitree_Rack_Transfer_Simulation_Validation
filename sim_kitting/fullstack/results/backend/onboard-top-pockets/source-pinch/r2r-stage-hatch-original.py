from pathlib import Path
import shutil, json
base=Path.home()/'.local/share/reel-to-real';s=base/'onboard-frozen-hatch-withdraw-aj';d=base/'onboard-frozen-hatch-original-ak'
if d.exists():raise SystemExit('Immutable source exists')
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=d/'sim_kitting/fullstack'
def edit(name,old,new):
 p=fs/name;txt=p.read_text();assert txt.count(old)==1,(name,old);p.write_text(txt.replace(old,new))
edit('onboard_control.py','top_receiver_recess=False,**kwargs','top_receiver_recess=False,original_d03_receiver=False,**kwargs')
edit('onboard_control.py','        self.top_receiver_recess=top_receiver_recess','        self.original_d03_receiver=original_d03_receiver\n        self.top_receiver_recess=top_receiver_recess')
edit('onboard_control.py','        if self.top_receiver_recess:\n            from .onboard_top_receiver import hatch_top_receiver','        if self.top_receiver_recess and not self.original_d03_receiver:\n            from .onboard_top_receiver import hatch_top_receiver')
edit('onboard_control.py','top_receiver_recess=self.top_receiver_recess,top_look_fixes=', 'original_d03_receiver=self.original_d03_receiver,top_receiver_recess=self.top_receiver_recess and not self.original_d03_receiver,top_look_fixes=')
edit('onboard_trials.py',"'top_receiver_recess':False}","'top_receiver_recess':False,'original_d03_receiver':False}")
p=fs/'onboard-settings.json';options=json.loads(p.read_text());options['original_d03_receiver']=True;p.write_text(json.dumps(options,indent=2)+'\n')
audit=fs/'results/onboard-audit.json'
if audit.exists():audit.unlink()
