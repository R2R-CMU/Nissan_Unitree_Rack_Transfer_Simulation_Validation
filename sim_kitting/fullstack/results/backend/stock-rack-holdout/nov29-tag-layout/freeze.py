"""One frozen label layout on the same stock robot, rack, free parts and actuators."""
from pathlib import Path
import os,shutil,tempfile
base=Path.home()/'.local/share/reel-to-real'
source=base/'onboard-frozen-stock-pilot-am'
target=base/'onboard-frozen-stock-tags94-ba'
def edit(root,name,old,new):
    p=root/name; s=p.read_text()
    if s.count(old)!=1: raise RuntimeError((name,old,s.count(old)))
    p.write_text(s.replace(old,new))
if not target.exists():
    with tempfile.TemporaryDirectory(dir=base) as t:
        copy=Path(t)/'repo';shutil.copytree(source,copy,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        fs=copy/'sim_kitting/fullstack'
        edit(fs,'onboard_vision.py','for slot in range(15):\n            _, y, z = cell(station,slot)',
             'for slot in range(15):\n            if slot % 5 in (1,3):\n                continue\n            _, y, z = cell(station,slot)')
        edit(fs,'onboard_vision.py','fiducials(end_board=True).items()', 'fiducials(end_board=False).items()')
        edit(fs,'onboard_labels.py','def _face_corners(face):', '''def retained_serial_faces(family):
    # Keep the original printed IDs on the front, top and pickup feature.
    return ((index,face) for index,face in enumerate(_faces(family)) if index in (0,1,4))

def _face_corners(face):''')
        edit(fs,'onboard_labels.py','in enumerate(_faces(family)):', 'in retained_serial_faces(family):')
        edit(fs,'onboard_labels.py','faces = _faces(family)','faces = dict(retained_serial_faces(family))')
        edit(fs,'onboard_labels.py','if first <= i < first + len(faces)','if i-first in faces')
        for file,fn in [('onboard_hatch_source.py','p.part_type'),('onboard_top_empty.py','family')]:
            p=fs/file;s=p.read_text();assert 'enumerate(_faces('+fn+'))' in s
            s=s.replace('_faces, _face_corners','retained_serial_faces, _face_corners').replace('enumerate(_faces('+fn+'))','retained_serial_faces('+fn+')')
            p.write_text(s)
        (fs/'results/onboard-audit.json').unlink(missing_ok=True)
        os.rename(copy,target)
print(target)
