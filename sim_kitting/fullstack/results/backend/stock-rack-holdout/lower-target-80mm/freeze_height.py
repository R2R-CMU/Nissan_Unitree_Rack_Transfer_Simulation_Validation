"""Freeze the untouched-rack AM policy with only the destination shelving lowered."""
from pathlib import Path
import json
import os
import shutil
import tempfile

base=Path.home()/'.local/share/reel-to-real'
source=base/'onboard-frozen-stock-pilot-am'
destination=base/'onboard-frozen-lower-ar'
def change(text,old,new):
    assert text.count(old)==1,old
    return text.replace(old,new)

if not destination.exists():
    with tempfile.TemporaryDirectory(dir=base) as temp:
        staging=Path(temp)/'tree'
        shutil.copytree(source,staging,symlinks=True,ignore=shutil.ignore_patterns('__pycache__','*.pyc','backend'))
        folder=staging/'sim_kitting/fullstack'
        p=folder/'compact_cell.py';s=p.read_text()
        s=change(s,"REAR=.64","TARGET_SHELF_OFFSET = -0.080  # metres relative to the original pilot cart\nREAR=.64")
        s=change(s,"SHELF_Z+(1-row)*HEIGHT[station]","SHELF_Z+(1-row)*HEIGHT[station]+(TARGET_SHELF_OFFSET if station=='target' else 0.)")
        for old,new in [("else 1.32]","else 1.32+TARGET_SHELF_OFFSET]"),
                        ("else 1.67]","else 1.67+TARGET_SHELF_OFFSET]"),
                        ("world('target',[.48,.72,1.20])","world('target',[.48,.72,1.20+TARGET_SHELF_OFFSET])"),
                        ("else 1.48\n","else 1.48+TARGET_SHELF_OFFSET\n"),
                        ("[.493,.641,1.20]","[.493,.641,1.20+TARGET_SHELF_OFFSET]"),
                        ("[.486,.72,1.20]","[.486,.72,1.20+TARGET_SHELF_OFFSET]"),
                        ("style_racks(root,s,d)","style_racks(root,s,d,TARGET_SHELF_OFFSET)")]:
            s=change(s,old,new)
        p.write_text(s)
        p=folder/'compact_visuals.py';s=p.read_text()
        s=change(s,'def style_racks(root, source_body, target_body):','def style_racks(root, source_body, target_body, target_offset=0.):')
        s=change(s,'rack(asset, target_body, "target", (1.181, 0.873, 0.565), 0.225, 1.48)','rack(asset, target_body, "target", tuple(z+target_offset for z in (1.181, 0.873, 0.565)), 0.225, 1.48+target_offset)')
        p.write_text(s)
        p=folder/'onboard_trials.py';s=p.read_text();s=change(s,"    # Include physical landmark bitmaps",'    policy += ("compact_visuals.py",)\n    # Include physical landmark bitmaps');p.write_text(s)
        (folder/'results/onboard-audit.json').unlink(missing_ok=True)
        os.rename(staging,destination)
print(destination)
