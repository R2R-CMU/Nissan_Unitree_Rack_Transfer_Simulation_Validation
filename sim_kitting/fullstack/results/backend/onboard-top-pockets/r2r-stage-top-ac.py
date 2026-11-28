from pathlib import Path
import shutil
home=Path.home()/'.local/share/reel-to-real';s=home/'onboard-frozen-top-look-aa-r1';d=home/'onboard-frozen-top-look-ac'
if d.exists():raise RuntimeError('Immutable source exists')
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=d/'sim_kitting/fullstack'
shutil.copyfile('/tmp/r2r_look_stance.py',fs/'onboard_look_stance.py')
p=fs/'onboard_top_empty.py';t=p.read_text();assert t.count('w=TopInspection(p,move);p.update=w.update;p._verify=w.verify;return w')==1
p.write_text(t.replace('w=TopInspection(p,move);p.update=w.update;p._verify=w.verify;return w','from .onboard_look_stance import hold_stance\n    w=TopInspection(p,move);p.update=w.update;p._verify=w.verify;hold_stance(p,w);return w'))
p=fs/'onboard_trials.py';t=p.read_text();assert t.count("policy = ('onboard_top_empty.py'")==1;p.write_text(t.replace("policy = ('onboard_top_empty.py'","policy = ('onboard_look_stance.py','onboard_top_empty.py'"))
p=fs/'results/onboard-audit.json'
if p.exists():p.unlink()
