"""Add the identical physical sensor and bracket to the baseline without enabling its camera."""
import json
import os
from pathlib import Path
import shutil
import tempfile

study = Path(__file__).parent
base = Path.home()/'.local/share/reel-to-real'
source = base/'onboard-frozen-stock-tags94-ba'
target = base/json.loads((study/'mount-control.json').read_text())['frozen_tree']
if not target.exists():
    with tempfile.TemporaryDirectory(dir=base) as tmp:
        tree = Path(tmp)/'tree'
        shutil.copytree(source,tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        module = tree/'sim_kitting/fullstack/onboard_control.py'
        original = module.read_text()
        old = "        if self.sensor_profile == 'head-wrist-rgbd':\n            from .wrist_mount import install_wrist_camera"
        new = "        if self.sensor_profile in ('head-rgbd', 'head-wrist-rgbd'):\n            from .wrist_mount import install_wrist_camera"
        assert original.count(old) == 1
        module.write_text(original.replace(old, new))
        (tree/'sim_kitting/fullstack/results/onboard-audit.json').unlink()
        os.rename(tree, target)
print(target)
