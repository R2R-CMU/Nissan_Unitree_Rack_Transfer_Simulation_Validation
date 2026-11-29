from pathlib import Path
import shutil
root = Path.home()/'.local/share/reel-to-real'
src = root/'onboard-frozen-stock-pilot-am'
dst = root/'onboard-frozen-extraction-be'
if dst.exists():
    raise FileExistsError(dst)
shutil.copytree(src,dst,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
fs=dst/'sim_kitting/fullstack'
shutil.copyfile(Path(__file__).with_name('onboard_extraction_rate.py'),fs/'onboard_extraction_rate.py')
def insert(name,marker,add):
    p=fs/name
    text=p.read_text()
    assert text.count(marker)==1
    p.write_text(text.replace(marker,marker+add))
insert('onboard_control.py','        self.nav = self.policy.nav','\n        from .onboard_extraction_rate import enable\n        self.arm_rate=enable(self.policy)')
insert('onboard_replay.py',"    image_dir=folder/'sensors'",'\n    from .onboard_extraction_rate import enable\n    enable(policy)')
insert('onboard_trials.py',"policy = ('onboard_hatch_withdrawal.py',","'onboard_extraction_rate.py',")
(fs/'results/onboard-audit.json').unlink(missing_ok=True)
