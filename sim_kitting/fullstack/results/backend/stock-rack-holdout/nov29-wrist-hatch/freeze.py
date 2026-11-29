"""Build a separate, fingerprinted controller. The robot, worksurface and two sensors remain the control's."""
import json,os,shutil,tempfile
from pathlib import Path
study=Path(__file__).resolve().parent;p=json.loads((study/'protocol.json').read_text());base=Path.home()/'.local/share/reel-to-real';target=base/p['candidate_tree']
def change(path,a,b):
 s=path.read_text();assert s.count(a)==1,(a,s.count(a));path.write_text(s.replace(a,b))
if not target.exists():
 with tempfile.TemporaryDirectory(dir=base) as temp:
  tree=Path(temp)/'tree';shutil.copytree(base/p['control_tree'],tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'));fs=tree/'sim_kitting/fullstack'
  shutil.copyfile(study/'wrist_source.py', fs/'onboard_wrist_hatch.py')
  change(fs/'onboard_hatch_source.py','    guard = CenteredHatchPinch(policy)','    from .onboard_wrist_hatch import make_wrist_pinch\n    guard_type = make_wrist_pinch(CenteredHatchPinch) if "wrist" in policy.cameras else CenteredHatchPinch\n    guard = guard_type(policy)')
  change(fs/'onboard_hatch_withdrawal.py','        if lag > .036 or slipping:', '''        change = grip.grip_change() if hasattr(grip, 'grip_change') else None
        if change is not None and not self.clear:
            if change > .009:
                slipping = True
            elif change < .004 and np.max(np.abs(q-self.aperture)) < .32:
                slipping = False
        if lag > .036 or slipping:''')
  change(fs/'onboard_hatch_withdrawal.py','        p.targetq[p.fing_a] = p.closure*p.hand_shut','''        hand_target = p.closure*p.hand_shut
        if change is not None and .009 < change < .035 and not self.clear:
            hand_target = np.clip(1.045*hand_target, p.model.jnt_range[p.model.actuator_trnid[p.fing_a,0],0], p.model.jnt_range[p.model.actuator_trnid[p.fing_a,0],1])
            if not self.notes or self.notes[-1][1] != 'wrist_slip_grip':
                self.notes.append((round(p.clock,3),'wrist_slip_grip',round(1000*change,2)))
        p.targetq[p.fing_a] = hand_target''')
  change(fs/'onboard_trials.py',"policy = ('onboard_hatch_withdrawal.py'","policy = ('onboard_wrist_hatch.py','onboard_hatch_withdrawal.py'")
  (fs/'results/onboard-audit.json').unlink();os.rename(tree,target)
print(target)
