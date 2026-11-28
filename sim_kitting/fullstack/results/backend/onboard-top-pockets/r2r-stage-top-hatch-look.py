from pathlib import Path
import shutil
base=Path.home()/'.local/share/reel-to-real';s=base/'onboard-frozen-top-look-ac';d=base/'onboard-frozen-top-look-hatch-ae'
if d.exists():raise RuntimeError('Immutable source exists')
shutil.copytree(s,d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=d/'sim_kitting/fullstack';v=Path('/tmp/r2r-release-read-r7o0qSMj/sim_kitting/fullstack')
for n in ('onboard_tracked_serial.py','onboard_rgbd_serial.py'):shutil.copyfile(v/n,fs/n)
p=fs/'onboard_top_empty.py';t=p.read_text().replace('from .onboard_labels import PrintedPartReader','from .onboard_labels import PrintedPartReader\nfrom .onboard_tracked_serial import TrackedSerial')
t=t.replace('self.p=p;self.move=move;self.reader=PrintedPartReader();','self.p=p;self.move=move;self.reader=TrackedSerial();')
t=t.replace("self.nominal=np.radians([-10,-12,-28.])","self.nominal=np.radians([-40,14,-28.])")
t=t.replace("self.p.part_type=='lh_upper_b_pillar'","self.p.part_type=='upper_hatch_finisher'").replace("pos[2]+=.054  # flange-frame origin from B-pillar CAD","pos[0]+=.036;pos[2]+=.019  # target origin for the hatch drawing")
# Allow up to 1.42 s to move the 40-degree waist axis; keep a short bounded observation period.
t=t.replace("p.stage_age>1.70","p.stage_age>2.20")
p.write_text(t)
p=fs/'onboard_trials.py';t=p.read_text().replace("policy = ('onboard_look_stance.py'","policy = ('onboard_tracked_serial.py','onboard_rgbd_serial.py','onboard_look_stance.py'");p.write_text(t)
