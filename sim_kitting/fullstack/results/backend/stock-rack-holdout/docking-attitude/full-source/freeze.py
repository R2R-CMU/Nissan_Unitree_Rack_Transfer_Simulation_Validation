"""Install the restored-comparison correction in a separate immutable policy."""
import ast
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
study=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real'
base=root/'onboard-frozen-stock-pilot-am'
candidate=root/'onboard-frozen-stock-head-tilt-ax'
if candidate.exists():
    raise SystemExit(f'Candidate exists at {candidate}')
compare=study/'compare.py' if (study/'compare.py').exists() else study.parent/'compare.py'
source=compare.read_text()
fn=next(node for node in ast.parse(source).body if isinstance(node,ast.FunctionDef) and node.name=='head_correction')
function=ast.get_source_segment(source,fn)
with tempfile.TemporaryDirectory(dir=root) as stage:
    tree=Path(stage)/'repo'
    shutil.copytree(base,tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__','*.pyc','backend'))
    fs=tree/'sim_kitting/fullstack'
    text='''"""Head RGB-D estimate of gravity during rack insertion."""
import mujoco
import numpy as np
from .onboard_labels import PrintedPartReader
from .onboard_state import rotation
from .onboard_top_empty import optical_fit

'''
    (fs/'onboard_dock_attitude.py').write_text(text+function+'\n')
    def insert(filename,old,new):
        p=fs/filename
        s=p.read_text()
        assert s.count(old)==1,(filename,old)
        p.write_text(s.replace(old,new))
    install='            self.source_pull=enable_hatch_withdrawal(self.policy,self.source_pinch)'
    insert('onboard_control.py',install,install+'''
            from .onboard_dock_attitude import head_correction
            self.dock_attitude = head_correction(self.policy)''')
    insert('onboard_control.py','return dict(source_withdrawal=','return dict(dock_attitude=self.dock_attitude if self.top_receiver_recess else [],source_withdrawal=')
    install='        enable_hatch_withdrawal(policy,enable_source_pinch(policy))'
    insert('onboard_replay.py',install,install+'''
        from .onboard_dock_attitude import head_correction
        head_correction(policy)''')
    insert('onboard_trials.py',"policy = ('onboard_hatch_withdrawal.py'", "policy = ('onboard_dock_attitude.py','onboard_hatch_withdrawal.py'")
    (fs/'results/onboard-audit.json').unlink(missing_ok=True)
    (study/'freeze-receipt.json').write_text(json.dumps({'base':base.name,'candidate':candidate.name,'function_sha256':hashlib.sha256(function.encode()).hexdigest(),'inputs':['raw head RGB','head depth','surveyed rack marker coordinates','calibrated robot kinematics','IMU pose estimate'],'methods':['match both recorded full-source starts','live actuator-only plant','repeat normal empty-world replay']},indent=2)+'\n')
    os.rename(tree,candidate)
