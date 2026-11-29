from pathlib import Path
import shutil
root = Path.home()/'.local/share/reel-to-real'
src = root/'onboard-frozen-door-retention-ar'
dst = root/'onboard-frozen-door-rate-bc'
if dst.exists():
    raise FileExistsError(dst)
shutil.copytree(src,dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dst/'sim_kitting/fullstack'
shutil.copyfile(Path(__file__).with_name('onboard_loaded_arm_rate.py'),fs/'onboard_loaded_arm_rate.py')
def insert(name,marker,add):
    p=fs/name
    text=p.read_text()
    assert text.count(marker)==1
    p.write_text(text.replace(marker,marker+add))
insert('onboard_control.py','        self.door_grip=enable_door_grip(self.policy)','\n        from .onboard_loaded_arm_rate import enable\n        self.arm_rate=enable(self.policy)')
insert('onboard_replay.py','    enable_door_grip(policy)','\n    from .onboard_loaded_arm_rate import enable\n    enable(policy)')
insert('onboard_trials.py',"policy = ('onboard_door_grip.py',","'onboard_loaded_arm_rate.py',")
(fs/'results/onboard-audit.json').unlink(missing_ok=True)
