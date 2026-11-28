"""Freeze the existing head-camera policy with the untouched pilot receiver."""
from pathlib import Path
import json
import os
import shutil
import tempfile

base = Path.home() / '.local/share/reel-to-real'
source = base / 'onboard-frozen-hatch-original-ak'
target = base / 'onboard-frozen-stock-pilot-am'
settings = Path('sim_kitting/fullstack/onboard-settings.json')
options = json.loads((source/settings).read_text())
assert options['original_d03_receiver'] and options['hatch_flange_clearance']
options['hatch_flange_clearance'] = False
if not target.exists():
    with tempfile.TemporaryDirectory(dir=base) as staging:
        tree = Path(staging)/'tree'
        shutil.copytree(source, tree, symlinks=True, ignore=shutil.ignore_patterns('__pycache__'))
        (tree/settings).write_text(json.dumps(options,indent=2)+'\n')
        (tree/'sim_kitting/fullstack/results/onboard-audit.json').unlink(missing_ok=True)
        os.rename(tree,target)
assert json.loads((target/settings).read_text()) == options
print(target)
