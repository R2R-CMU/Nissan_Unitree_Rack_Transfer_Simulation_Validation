from pathlib import Path
import shutil,json
base=Path.home()/'.local/share/reel-to-real';s=base/'onboard-frozen-top-receiver-ad';d=base/'onboard-frozen-top-combined-ag';assist=base/'onboard-frozen-top-look-hatch-af/sim_kitting/fullstack'
if d.exists():raise RuntimeError('Frozen source exists')
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=d/'sim_kitting/fullstack'
for n in ['onboard_look_stance.py','onboard_top_empty.py']:shutil.copy(assist/n,fs/n)
def edit(fn,old,new):
 p=fs/fn;t=p.read_text();assert t.count(old)==1,(fn,old,t.count(old));p.write_text(t.replace(old,new))
edit('onboard_control.py','        self.nav = self.policy.nav',"""        if self.top_receiver_recess:
            from .onboard_top_empty import enable_top_inspection
            self.top_inspection=enable_top_inspection(self.policy)
        self.nav = self.policy.nav""")
edit('onboard_control.py','        last = getattr(self,',"""        if self.top_receiver_recess and self.top_inspection.active() and p.phase=='verify_placement':
            need_pose=True
        last = getattr(self,""")
edit('onboard_control.py','        return dict(top_receiver_recess=self.top_receiver_recess,profile=self.sensor_profile','        return dict(top_receiver_recess=self.top_receiver_recess,top_look_fixes=self.top_inspection.notes if self.top_receiver_recess else [],profile=self.sensor_profile')
edit('onboard_top_empty.py', '        p=self.p; out=self.original_update(sample,frames)',"""        p=self.p
        if p.phase!='verify_placement':
            # The existing pick/drive program consumes RGB. Read registered depth
            # from this same camera only when inspecting the released hatch.
            from dataclasses import replace
            frames={name:replace(frame,depth=None) if name=='head' and frame.depth is not None else frame
                    for name,frame in frames.items()}
        out=self.original_update(sample,frames)""")
edit('onboard_trials.py',"policy = ('onboard_top_receiver.py'","policy = ('onboard_top_empty.py','onboard_look_stance.py','onboard_top_receiver.py'")
edit('onboard_replay.py',"    image_dir=folder/'sensors'", """    if recipe['options'].get('top_receiver_recess'):
        from .onboard_top_empty import enable_top_inspection
        enable_top_inspection(policy)
    image_dir=folder/'sensors'""")
p=fs/'results/onboard-audit.json'
if p.exists():p.unlink()
