from pathlib import Path
import shutil,json
home=Path.home()/'.local/share/reel-to-real'; prev=home/'onboard-frozen-top-look-z';dest=home/'onboard-frozen-top-look-aa'; baseline=home/'onboard-frozen-l-clear'/'sim_kitting/fullstack'
if dest.exists():raise RuntimeError('immutable source exists')
shutil.copytree(prev,dest,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=dest/'sim_kitting/fullstack'
def copy(name):shutil.copyfile(baseline/name,fs/name)
def edit(file,old,new):
 p=fs/file;s=p.read_text();assert s.count(old)==1,(file,old,s.count(old));p.write_text(s.replace(old,new))
# Transport and recorder from L, policy/scene from D.
for n in ('onboard_state.py','onboard_replay.py','onboard_capture.py','onboard_score.py'):copy(n)
orig=(fs/'onboard_trials.py').read_text();new=(baseline/'onboard_trials.py').read_text()
first=orig[:orig.index('def randomize_world')].replace("'serial_stock': False}","'serial_stock': False,'top_pocket_look':False}").replace("    policy = (","    policy = ('onboard_top_empty.py','onboard_replay.py',")
(fs/'onboard_trials.py').write_text(first+new[new.index('def randomize_world'):])
edit('onboard_control.py','inspection_recovery=False,serial_stock=False,**kwargs):','inspection_recovery=False,serial_stock=False,top_pocket_look=False,**kwargs):')
edit('onboard_control.py','        self.nav = self.policy.nav', '''        self.top_pocket_look=top_pocket_look
        self.top_inspection=None
        if top_pocket_look:
            from .onboard_top_empty import enable_top_inspection
            self.top_inspection=enable_top_inspection(self.policy)
        self.nav = self.policy.nav''')
edit('onboard_control.py','        last = getattr(self,', '''        if self.top_inspection and self.top_inspection.active() and p.phase=='verify_placement':
            need_pose=True
        last = getattr(self,''')
edit('onboard_control.py','        return dict(profile=self.sensor_profile','        return dict(top_pocket_look=self.top_pocket_look,top_look_fixes=self.top_inspection.notes if self.top_inspection else [],profile=self.sensor_profile')
edit('onboard_replay.py',"    image_dir=folder/'sensors'", """    if recipe['options'].get('top_pocket_look'):
        from .onboard_top_empty import enable_top_inspection
        enable_top_inspection(policy)
    image_dir=folder/'sensors'""")
p=fs/'onboard-settings.json';p.write_text(json.dumps({**json.loads(p.read_text()),'top_pocket_look':True},indent=2)+'\n')
audit=fs/'results/onboard-audit.json'
if audit.exists():audit.unlink()
src=(fs/'onboard_top_empty.py').read_text()
src=src.replace('self.original_verify=p._verify','self.last_root=None;self.initial_root=None;self.outcome=None;self.restore_since=None\n        self.original_verify=p._verify')
src=src.replace("        f=p.camera_frames.get('head')","""        if self.outcome is not None:
            if p.clock-self.restore_since>=1.15:
                if self.outcome=='accepted':p._accept_release()
                else:p._fail('placement_unverified_by_camera')
            return
        f=p.camera_frames.get('head')""")
src=src.replace("            pose=None if eye is None", """            if eye is not None:
                camera=p.data.cam('g1_head_rgb')
                camera_to_root=camera.xmat.reshape(3,3).T@(p.data.body('pelvis').xpos-camera.xpos)
                self.last_root=(eye[0]+eye[1]@camera_to_root)[:2]
                if self.initial_root is None:self.initial_root=self.last_root.copy()
            pose=None if eye is None""")
src=src.replace("p._accept_release();return\n        if p.stage_age>4.5:p._fail('placement_unverified_by_camera')","""self.outcome='accepted';self.restore_since=p.clock;return
        moved=(self.initial_root is not None and np.linalg.norm(self.last_root-self.initial_root)>.22)
        if p.stage_age>1.70 or moved:
            self.outcome='unconfirmed';self.restore_since=p.clock""")
src=src.replace("self.waist+=np.clip(self.nominal-self.waist,-.53*dt,.53*dt)","""target=self.nominal if self.outcome is None else np.zeros(3)
                rate=.53 if self.outcome is None else .72
                self.waist+=np.clip(target-self.waist,-rate*dt,rate*dt)""")
(fs/'onboard_top_empty.py').write_text(src)
