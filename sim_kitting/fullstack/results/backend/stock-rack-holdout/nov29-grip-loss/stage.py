"""Freeze the reduced-tag candidate without changing the team station's order defaults."""
import os
import shutil
import tempfile
from pathlib import Path

root=Path.home()/'.local/share/reel-to-real'
candidate=root/'onboard-frozen-grip-loss-bf'
source=root/'onboard-frozen-stock-tags94-ba'
if candidate.exists():
    raise FileExistsError(candidate)

def change(path, old, new):
    text=path.read_text()
    if text.count(old)!=1:
        raise ValueError((path,old))
    path.write_text(text.replace(old,new))

with tempfile.TemporaryDirectory(dir=root) as tmp:
    copy=Path(tmp)/'repo'
    shutil.copytree(source,copy,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
    core=copy/'sim_kitting/fullstack'
    shutil.copy2(Path(__file__).with_name('onboard_grip_loss.py'),core/'onboard_grip_loss.py')
    policy=core/'onboard_control.py'
    change(policy,'        self.odometry = Odometry()', '''        self.odometry = Odometry()
        from .onboard_grip_loss import GripLoadMonitor
        self.grip_load_monitor = GripLoadMonitor()''')
    change(policy,'        if self.clock-self.order_start>120.:', '''        grip_loss = self.grip_load_monitor.observe(self.clock,self.phase,sample.position[self.fing_a])
        if grip_loss and self.status=='running':
            self.events.append(dict(t=round(self.clock,3), event='closed_hand_unloaded', phase=self.phase, **grip_loss))
            self._leg(np.zeros(3))
            self.targetq[self.arm_a] = sample.position[self.arm_a]
            self._fail('grip_load_lost')
        elif self.clock-self.order_start>120.:''')
    change(policy,'        return output\n','        self.grip_load_monitor.closed_command = output[self.fing_a].copy()\n        return output\n')
    change(core/'onboard_trials.py',"policy = ('onboard_hatch_withdrawal.py',","policy = ('onboard_grip_loss.py','onboard_hatch_withdrawal.py',")
    (core/'results/onboard-audit.json').unlink()
    os.rename(copy,candidate)
