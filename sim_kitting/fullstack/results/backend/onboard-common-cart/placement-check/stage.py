from pathlib import Path
import json, shutil, sys
from hashlib import sha256
base = Path.home() / '.local/share/reel-to-real'
source = base / 'onboard-frozen-common-u'
dest = base / 'onboard-frozen-common-v'
if dest.exists():
    raise SystemExit(f'Already present: {dest}')
shutil.copytree(source, dest, symlinks=True, ignore=shutil.ignore_patterns('__pycache__'))
fs = dest/'sim_kitting/fullstack'
def once(file, old, new):
    path=fs/file
    s=path.read_text()
    assert s.count(old)==1,(file,s.count(old))
    path.write_text(s.replace(old,new))
once('onboard_mixed.py','from .onboard_recovery import InspectionPolicy','from .onboard_recovery import InspectionPolicy\nfrom .onboard_seating import SeatingPolicy')
once('onboard_mixed.py','class MixedShipmentPolicy(DoorInspectionPolicy):','class MixedShipmentPolicy(DoorInspectionPolicy):\n    rack_relative_pillar_release = False\n')
once('onboard_mixed.py','    def _view(self, around, prior):\n','    def _view(self, around, prior):\n        if self.rack_relative_pillar_release and self.part_type == PILLAR and self.phase in (\'withdraw\', \'verify_placement\'):\n            return SeatingPolicy._view(self, around, prior)\n')
once('onboard_control.py','mixed_workcell=False,**kwargs):','mixed_workcell=False,rack_relative_pillar_release=False,**kwargs):')
once('onboard_control.py','        self.mixed_workcell = mixed_workcell\n','        self.mixed_workcell = mixed_workcell\n        self.rack_relative_pillar_release = rack_relative_pillar_release\n        if rack_relative_pillar_release and not mixed_workcell:\n            raise ValueError(\'Rack-relative pillar verification requires the common cart.\')\n')
once('onboard_control.py','        if self.flush_serials:\n            from .onboard_flush import FlushSerialVision','        self.policy.rack_relative_pillar_release = rack_relative_pillar_release\n        if self.flush_serials:\n            from .onboard_flush import FlushSerialVision')
once('onboard_trials.py',"'mixed_workcell': False}","'mixed_workcell': False,'rack_relative_pillar_release':False}")
once('onboard_replay.py',"    if not (use_combined or recipe", "    policy.rack_relative_pillar_release=recipe['options'].get('rack_relative_pillar_release',False)\n    if not (use_combined or recipe")
cfg=fs/'onboard-settings.json'
cfg.write_text(json.dumps({**json.loads(cfg.read_text()),'rack_relative_pillar_release':True},indent=2)+'\n')
# Keep U's evidence in U only. Main qualification script will collect fresh V evidence.
(fs/'results'/'onboard-audit.json').unlink()
print(dest)
