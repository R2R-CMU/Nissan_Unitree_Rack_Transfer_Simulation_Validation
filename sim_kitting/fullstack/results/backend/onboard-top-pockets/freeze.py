from pathlib import Path
import json,shutil
base=Path.home()/'.local/share/reel-to-real';s=base/'onboard-frozen-l-clear';d=base/'onboard-frozen-top-y'
if d.exists():raise RuntimeError(f'Exists: {d}')
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=d/'sim_kitting/fullstack';shutil.copyfile('/tmp/r2r-top-pocket.py',fs/'onboard_top_pocket.py')
def replace(file,old,new):
 p=fs/file;v=p.read_text();assert v.count(old)==1,(file,v.count(old));p.write_text(v.replace(old,new))
replace('onboard_trials.py',"'hatch_flange_clearance':False}","'hatch_flange_clearance':False,'top_pocket':False}")
replace('onboard_trials.py','    policy = (','    policy = (\'onboard_top_pocket.py\',')
replace('onboard_control.py','hatch_flange_clearance=False,**kwargs):','hatch_flange_clearance=False,top_pocket=False,**kwargs):')
replace('onboard_control.py','        self.nav = self.policy.nav','        self.top_pocket=top_pocket\n        if top_pocket:\n            from .onboard_top_pocket import enable_top_pocket\n            enable_top_pocket(self.policy)\n        self.nav = self.policy.nav')
replace('onboard_control.py','                    hatch_flange_clearance=self.hatch_flange_clearance,','                    hatch_flange_clearance=self.hatch_flange_clearance,top_pocket=self.top_pocket,')
p=fs/'onboard_replay.py';t=p.read_text()
needle="    policy=cls(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])"
assert t.count(needle)==1
p.write_text(t.replace(needle,needle+"\n    if recipe['options'].get('top_pocket'):\n        from .onboard_top_pocket import enable_top_pocket\n        enable_top_pocket(policy)"))
p=fs/'onboard-settings.json';p.write_text(json.dumps({**json.loads(p.read_text()),'top_pocket':True},indent=2)+'\n')
p=fs/'results/onboard-audit.json'
if p.exists():p.unlink()
